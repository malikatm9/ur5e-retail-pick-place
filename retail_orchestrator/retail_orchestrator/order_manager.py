import math
import queue
import threading
import time

import rclpy
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from retail_interfaces.msg import Order
from retail_planning import goto_joints, goto_pose
import py_trees

from retail_orchestrator.pick_tree import build_item_tree
from std_msgs.msg import Float64, String
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from sensor_msgs.msg import JointState
from builtin_interfaces.msg import Duration

# Joint angles of the safe start pose the simulation starts in.
HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]

# Drop: tool0 directly above the drop_bin on the packing table at (-0.20, -0.40)
# (retail_shelf.sdf), gripper pointing straight down. Out of the camera's view.
DROP_XY = (-0.20, -0.40)
DROP_QUAT = (0.0, 1.0, 0.0, 0.0)  # tool z-axis down
BIN_TOP_Z = 0.40       # top of the bin walls
# Clearance above the bin walls for the fingertips / carried item. Items already in the
# bin are not in MoveIt's scene and can stand up to ~0.11 m above the walls (box on end).
DROP_MARGIN = 0.15

# Items from retail_shelf.sdf (placeholder until perception provides them):
# x of the front face, y and z of the centre, in base_link.
ITEMS = {
    "cereal_box": {"front_x": 0.645, "y": 0.0, "z": 0.226},
    "glass_jar": {"front_x": 0.7025, "y": 0.0, "z": 0.461},
    "pill_vial": {"front_x": 0.725, "y": 0.0, "z": 0.681},
}

# Half the item's depth in x, to turn a detected centre into a front face.
HALF_X = {"cereal_box": 0.095, "glass_jar": 0.0375, "pill_vial": 0.015}

# Front edge of the shelf boards (retail_shelf.sdf). On retreat the carried item is
# pulled back until its back face is EXTRACT_MARGIN in front of this edge.
SHELF_FRONT_X = 0.60
EXTRACT_MARGIN = 0.03
# At the pre-grasp the open fingertips stay this far in front of the shelf edge, so the
# planned move ends in open space and the straight-line approach enters the shelf.
SHELF_CLEARANCE = 0.05
# After the retreat the item is lifted straight up to this tool0 height (above the
# shelf top at 0.75 m), so the move to the bin starts in open space.
Z_TRANSPORT = 0.80

# Gripper (retail_sim/urdf/parallel_gripper.xacro): finger joint q = 0 open,
# 0.045 fully closed. If the fingers close past GRIP_EMPTY nothing is held.
FINGERS = ["gripper_left_finger_joint", "gripper_right_finger_joint"]
GRIP_OPEN, GRIP_CLOSED, GRIP_EMPTY = 0.0, 0.045, 0.042
# Keep IK goals clear of the elbow's +-2.99 rad limit (UR safety limits).
ELBOW_MAX = 2.9
GRIPPER_LINKS = ["gripper_palm", "gripper_left_finger", "gripper_right_finger"]


class OrderManager(Node):
    def __init__(self):
        super().__init__("order_manager")
        # tool0 sits finger_length behind the item centre (jaw-centred grasp).
        # Pre-grasp: fingertips (finger_tip ahead of tool0) `clearance` in front
        # of the item's front face, so the open fingers never start around the item.
        self.declare_parameter("finger_length", 0.15)
        self.declare_parameter("finger_tip", 0.18)
        self.declare_parameter("clearance", 0.02)
        self.declare_parameter("attempts", 3)
        # Velocity/acceleration scaling while carrying an item (slower moves keep the
        # arm within the controller's tracking tolerance under load).
        self.declare_parameter("carry_speed", 0.12)
        self._client = ActionClient(self, MoveGroup, "/move_action")
        self._grip_pub = self.create_publisher(Float64, "/gripper/command", 10)
        self._scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene")
        self._ik_client = self.create_client(GetPositionIK, "/compute_ik")
        self._cart_client = self.create_client(GetCartesianPath, "/compute_cartesian_path")
        self._exec_client = ActionClient(self, ExecuteTrajectory, "/execute_trajectory")
        self._joints = {}
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self._held = None
        self._backout = None
        self._tree_shown = False
        self._status = self.create_publisher(String, "/order_status", 10)
        self._orders = queue.Queue()
        self.declare_parameter("use_perception", True)
        self.declare_parameter("max_age", 30.0)  # wall seconds; camera is slow under software GL
        self._seen = {}
        for n in ITEMS:
            self.create_subscription(
                PoseStamped, f"/perception/{n}",
                lambda m, n=n: self._on_seen(n, m), 1)
        self.create_subscription(Order, "/order", self._on_order, 10)
        self.get_logger().info("order_manager ready, waiting for orders on /order")

    def _on_order(self, msg):
        self.get_logger().info(f"received order {msg.order_id}: {list(msg.items)}")
        self._orders.put(msg)

    def _on_joints(self, msg):
        for n, q in zip(msg.name, msg.position):
            self._joints[n] = q

    def _on_seen(self, name, msg):
        p = msg.pose.position
        self._seen[name] = (p.x, p.y, p.z, time.time())

    def _locate(self, name):
        if self.get_parameter("use_perception").value:
            end = time.time() + 3.0
            while time.time() < end:
                s = self._seen.get(name)
                if s and time.time() - s[3] < self.get_parameter("max_age").value:
                    self._say(f"{name}: detected x={s[0]:.3f} y={s[1]:.3f} z={s[2]:.3f}")
                    return {"front_x": s[0] - HALF_X[name], "y": s[1], "z": s[2]}
                time.sleep(0.1)
            self._say(f"{name}: no recent detection, using fixed position")
        return ITEMS[name]

    def _say(self, text):
        self.get_logger().info(text)
        self._status.publish(String(data=text))

    def worker(self):
        if not self._client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error("/move_action not available - is MoveIt running?")
            return
        while rclpy.ok():
            try:
                order = self._orders.get(timeout=0.5)
            except queue.Empty:
                continue
            self._process(order)

    def _process(self, order):
        done, failed = [], []
        for name in order.items:
            if name not in ITEMS:
                self._say(f"{order.order_id}: unknown item '{name}', skipping")
                failed.append(name)
                continue
            if self._run_item_tree(order.order_id, name):
                done.append(name)
            else:
                failed.append(name)
        self._say(f"{order.order_id}: finished, placed={done} failed={failed}")

    def plan_item(self, name):
        """Locate the item and compute every waypoint of its pick-and-place."""
        item = self._locate(name)
        f_len = self.get_parameter("finger_length").value
        f_tip = self.get_parameter("finger_tip").value
        centre_x = item["front_x"] + HALF_X[name]
        x_grasp = centre_x - f_len
        x_pre = min(item["front_x"] - f_tip - self.get_parameter("clearance").value,
                    SHELF_FRONT_X - SHELF_CLEARANCE - f_tip)
        y, z = item["y"], item["z"]
        # Retreat far enough that the whole item leaves the shelf (deep items need more).
        x_back = item["front_x"] + 2 * HALF_X[name]
        x_out = min(x_pre, SHELF_FRONT_X - EXTRACT_MARGIN - (x_back - x_grasp))
        # Pointing down, the item hangs HALF_X below the grasp centre, which is
        # finger_length below tool0; the fingertips reach finger_tip below tool0.
        drop_z = BIN_TOP_Z + DROP_MARGIN + max(f_tip, f_len + HALF_X[name])
        self._backout = (x_pre, y, z)  # safe point in front of the shelf for recovery
        return {
            "pre": (x_pre, y, z),
            "grasp": (x_grasp, y, z),
            "out": (x_out, y, z),
            "lift": (x_out, y, max(z, Z_TRANSPORT)),
            "drop": (*DROP_XY, drop_z),
            "drop_quat": DROP_QUAT,
            "carry_speed": self.get_parameter("carry_speed").value,
            "home": HOME,
        }

    def _run_item_tree(self, order_id, name):
        """Build the behaviour tree for one item and tick it at 10 Hz until it finishes."""
        root = build_item_tree(self, order_id, name, ITEMS,
                               self.get_parameter("attempts").value)
        if not self._tree_shown:
            self.get_logger().info("item behaviour tree:\n" + py_trees.display.ascii_tree(root))
            self._tree_shown = True
        tree = py_trees.trees.BehaviourTree(root)
        tree.tick()
        while root.status == py_trees.common.Status.RUNNING and rclpy.ok():
            time.sleep(0.1)
            tree.tick()
        return root.status == py_trees.common.Status.SUCCESS

    def _recover(self):
        """After a failed item: let go of anything held, back out of the shelf, go home."""
        self._fingers(GRIP_OPEN)
        if self._held:
            self._detach(self._held)
        if not self._move_joints(HOME, "recover to home") and self._backout:
            self._back_out(self._backout)
            self._move_joints(HOME, "recover to home")

    def _gripper(self, command, name):
        if command == "open":
            ok = self._fingers(GRIP_OPEN)
            if self._held:
                self._detach(self._held)  # item has been released at the drop zone
            return ok
        if not self._fingers(GRIP_CLOSED):
            return False
        time.sleep(1.0)  # let the fingers settle on the item
        q = [self._joints.get(j) for j in FINGERS]
        if None in q:
            self._say("gripper: no finger joint states")
            return False
        self._say(f"gripper closed at q={q[0]:.3f}/{q[1]:.3f}")
        if max(q) > GRIP_EMPTY:
            self._say(f"{name}: a finger closed on nothing - grasp missed")
            return False
        if min(q) < 0.005:
            self._say(f"{name}: a finger did not close - grasp failed")
            return False
        return self._attach(name)

    def _fingers(self, q, timeout=10.0):
        """Command both fingers to q (0 open .. 0.045 closed) and wait until they stop
        (at q, or blocked by an item). Fingers are driven by a Gazebo position
        controller via the bridged /gripper/command topic."""
        end = time.time() + timeout
        last, still = None, 0
        while time.time() < end:
            self._grip_pub.publish(Float64(data=float(q)))
            time.sleep(0.2)
            now = [self._joints.get(j) for j in FINGERS]
            if None in now:
                continue
            if last is not None and max(abs(a - b) for a, b in zip(now, last)) < 2e-4:
                still += 1
                if still >= 5:  # ~1 s without moving
                    return True
            else:
                still = 0
            last = now
        self.get_logger().warning(f"fingers still moving after {timeout:.0f} s (target {q})")
        return True

    def _apply_scene(self, scene):
        if not self._scene.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("/apply_planning_scene not available")
            return False
        future = self._scene.call_async(ApplyPlanningScene.Request(scene=scene))
        return self._wait(future, 10.0) and future.result().success

    def _attach(self, name):
        """Move the item's collision object from the world onto the gripper in MoveIt,
        so planning knows it is carried and allows finger contact with it."""
        aco = AttachedCollisionObject()
        aco.link_name = "tool0"
        aco.object.id = name
        aco.object.operation = CollisionObject.ADD
        aco.touch_links = GRIPPER_LINKS
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        ok = self._apply_scene(scene)
        if ok:
            self._held = name
        self._say(f"{name}: attached in planning scene success={ok}")
        return ok

    def _detach(self, name):
        """Detach the item and drop it from the MoveIt world (it is no longer on the shelf)."""
        aco = AttachedCollisionObject()
        aco.link_name = "tool0"
        aco.object.id = name
        aco.object.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [aco]
        ok = self._apply_scene(scene)
        gone = CollisionObject(id=name, operation=CollisionObject.REMOVE)
        gone.header.frame_id = "base_link"
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [gone]
        ok = self._apply_scene(scene) and ok
        self._held = None
        self._say(f"{name}: detached and removed from planning scene success={ok}")
        return ok

    def _ik(self, x, y, z, quat=goto_pose.ORIENTATION, tries=5):
        """Collision-aware IK for tool0 at (x, y, z) with the fixed grasp orientation.
        /compute_ik restarts from random seeds and can return any of the arm's
        configurations (e.g. a flipped elbow or a joint wound by 2*pi), so several
        solutions are requested, each wrapped to within pi of the current joint
        angles, and the one closest to the current pose is used."""
        if not self._ik_client.wait_for_service(timeout_sec=5.0):
            return None
        current = [self._joints.get(j) for j in goto_joints.JOINTS]
        if None in current:
            return None
        best = None
        for _ in range(tries):
            req = GetPositionIK.Request()
            ik = req.ik_request
            ik.group_name = goto_joints.GROUP
            ik.robot_state.is_diff = True
            ik.avoid_collisions = True
            ik.ik_link_name = goto_pose.LINK
            ik.pose_stamped.header.frame_id = goto_pose.FRAME
            p = ik.pose_stamped.pose
            p.position.x, p.position.y, p.position.z = x, y, z
            (p.orientation.x, p.orientation.y, p.orientation.z,
             p.orientation.w) = quat
            ik.timeout = Duration(sec=1)
            future = self._ik_client.call_async(req)
            if not self._wait(future, 10.0):
                continue
            res = future.result()
            if res.error_code.val != MoveItErrorCodes.SUCCESS:
                continue
            js = dict(zip(res.solution.joint_state.name, res.solution.joint_state.position))
            q = [c + math.remainder(js[j] - c, 2 * math.pi)
                 for j, c in zip(goto_joints.JOINTS, current)]
            if abs(q[2]) > ELBOW_MAX:
                continue
            if best is None or math.dist(q, current) < math.dist(best, current):
                best = q
        return best

    def _move_pose(self, x, y, z, label, quat=goto_pose.ORIENTATION, speed=None, attempts=None):
        for attempt in range(1, (attempts or self.get_parameter("attempts").value) + 1):
            q = self._ik(x, y, z, quat)
            if q is not None:
                goal = goto_joints.build_goal(q, True)
            else:
                self.get_logger().info(f"{label}: IK found no collision-free solution, trying pose goal")
                goal = goto_pose.build_goal(x, y, z, True, quat)
            if speed is not None:
                goal.request.max_velocity_scaling_factor = speed
                goal.request.max_acceleration_scaling_factor = speed
            text = f"{label} x={x:.3f} y={y:.3f} z={z:.3f} try {attempt}"
            if self._run(goal, text):
                return True
            time.sleep(1.0)  # let joint states settle before retrying
        return False

    def _move_line(self, x, y, z, label, min_fraction=0.99, backout=None, avoid_collisions=True,
                   attempts=None):
        """Straight-line tool0 move (approach/retreat), keeping the grasp orientation.
        A sampling planner tends to detour and sweep a finger through the item here."""
        for attempt in range(1, (attempts or self.get_parameter("attempts").value) + 1):
            text = f"{label} (line) x={x:.3f} y={y:.3f} z={z:.3f} try {attempt}"
            if not self._cart_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().error("/compute_cartesian_path not available")
                return False
            req = GetCartesianPath.Request()
            req.header.frame_id = goto_pose.FRAME
            req.start_state.is_diff = True
            req.group_name = goto_joints.GROUP
            req.link_name = goto_pose.LINK
            target = Pose()
            target.position.x, target.position.y, target.position.z = x, y, z
            (target.orientation.x, target.orientation.y, target.orientation.z,
             target.orientation.w) = goto_pose.ORIENTATION
            req.waypoints = [target]
            req.max_step = 0.005
            req.avoid_collisions = avoid_collisions
            for field, value in (("max_velocity_scaling_factor", 0.1),
                                 ("max_acceleration_scaling_factor", 0.1)):
                if hasattr(req, field):
                    setattr(req, field, value)
            future = self._cart_client.call_async(req)
            if not self._wait(future, 20.0):
                self.get_logger().error(f"{text}: no answer")
                continue
            res = future.result()
            if res.fraction < min_fraction:
                self.get_logger().info(f"{text}: only {res.fraction:.0%} of the line is feasible")
                time.sleep(1.0)
                continue
            if res.fraction < 0.99:
                self.get_logger().info(f"{text}: executing {res.fraction:.0%} of the line")
            goal = ExecuteTrajectory.Goal(trajectory=res.solution)
            if self._run(goal, text, self._exec_client):
                return True
            time.sleep(1.0)
            if backout is not None:
                self._back_out(backout)
        return False

    def _back_out(self, target):
        """Straight line to a safe point in front of the shelf, allowing contact on the
        way: used when the gripper stopped touching the item or the shelf, where every
        collision-checked plan is refused."""
        x, y, z = target
        self._say(f"backing out to x={x:.3f}")
        return self._move_line(x, y, z, "back out", min_fraction=0.3, avoid_collisions=False)

    def _move_joints(self, positions, label, attempts=None):
        for attempt in range(1, (attempts or self.get_parameter("attempts").value) + 1):
            goal = goto_joints.build_goal(positions, True)
            if self._run(goal, f"{label} try {attempt}"):
                return True
            time.sleep(1.0)
        return False

    @staticmethod
    def _wait(future, timeout):
        end = time.time() + timeout
        while not future.done():
            if time.time() > end:
                return False
            time.sleep(0.05)
        return True

    def _run(self, goal, label, client=None):
        send = (client or self._client).send_goal_async(goal)
        if not self._wait(send, 20.0):
            self.get_logger().error(f"{label}: no answer from move_group")
            return False
        handle = send.result()
        if not handle.accepted:
            self.get_logger().error(f"{label}: goal rejected")
            return False
        result = handle.get_result_async()
        if not self._wait(result, 120.0):
            self.get_logger().error(f"{label}: timed out waiting for result")
            return False
        ec = result.result().result.error_code
        code = ec.val
        name = goto_pose.ERROR_NAMES.get(code, "UNKNOWN")
        extra = f" msg={ec.message!r} src={ec.source!r}" if code != MoveItErrorCodes.SUCCESS else ""
        self.get_logger().info(f"{label}: {name} ({code}){extra}")
        return code == MoveItErrorCodes.SUCCESS


def main():
    rclpy.init()
    node = OrderManager()
    threading.Thread(target=node.worker, daemon=True).start()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
