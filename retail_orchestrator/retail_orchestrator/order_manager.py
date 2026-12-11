import queue
import threading
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from moveit_msgs.msg import MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from retail_interfaces.msg import Order
from retail_planning import goto_joints, goto_pose
from std_msgs.msg import String
from moveit_msgs.action import MoveGroup

# Joint angles of the safe start pose the simulation starts in.
HOME = [0.0, -1.57, 0.0, -1.57, 0.0, 0.0]

# Drop zone: tool0 position (x, y, z) in base_link.
DROP = (0.35, -0.35, 0.40)

# Items from retail_shelf.sdf (placeholder until perception provides them):
# x of the front face, y and z of the centre, in base_link.
ITEMS = {
    "cereal_box": {"front_x": 0.445, "y": 0.0, "z": 0.226},
    "glass_jar": {"front_x": 0.5025, "y": 0.0, "z": 0.461},
    "pill_vial": {"front_x": 0.525, "y": 0.0, "z": 0.681},
}

# Half the item's depth in x, to turn a detected centre into a front face.
HALF_X = {"cereal_box": 0.095, "glass_jar": 0.0375, "pill_vial": 0.015}


class OrderManager(Node):
    def __init__(self):
        super().__init__("order_manager")
        # tool0 sits finger_length behind the item centre (jaw-centred grasp);
        # pre-grasp is a further `clearance` back along x.
        self.declare_parameter("finger_length", 0.15)
        self.declare_parameter("clearance", 0.065)
        self.declare_parameter("attempts", 3)
        self._client = ActionClient(self, MoveGroup, "/move_action")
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
            if self._pick_and_place(order.order_id, name):
                done.append(name)
            else:
                failed.append(name)
                self._move_joints(HOME, "recover to home")
        self._say(f"{order.order_id}: finished, placed={done} failed={failed}")

    def _pick_and_place(self, order_id, name):
        item = self._locate(name)
        centre_x = item["front_x"] + HALF_X[name]
        x_grasp = centre_x - self.get_parameter("finger_length").value
        x_pre = x_grasp - self.get_parameter("clearance").value
        y, z = item["y"], item["z"]
        steps = [
            ("pre-grasp", lambda: self._move_pose(x_pre, y, z, "pre-grasp")),
            ("approach", lambda: self._move_pose(x_grasp, y, z, "approach")),
            ("grasp", lambda: self._gripper("close", name)),
            ("retreat", lambda: self._move_pose(x_pre, y, z, "retreat")),
            ("move to drop", lambda: self._move_pose(*DROP, "drop zone")),
            ("release", lambda: self._gripper("open", name)),
            ("go home", lambda: self._move_joints(HOME, "home")),
        ]
        for label, action in steps:
            self._say(f"{order_id}/{name}: {label}")
            if not action():
                self._say(f"{order_id}/{name}: {label} FAILED")
                return False
        return True

    def _gripper(self, command, name):
        # Placeholder until the gripper exists.
        self.get_logger().info(f"gripper {command} on {name} (not attached yet)")
        time.sleep(0.5)
        return True

    def _move_pose(self, x, y, z, label):
        for attempt in range(1, self.get_parameter("attempts").value + 1):
            goal = goto_pose.build_goal(x, y, z, True)
            text = f"{label} x={x:.3f} y={y:.3f} z={z:.3f} try {attempt}"
            if self._run(goal, text):
                return True
            time.sleep(1.0)  # let joint states settle before retrying
        return False

    def _move_joints(self, positions, label):
        for attempt in range(1, self.get_parameter("attempts").value + 1):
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

    def _run(self, goal, label):
        send = self._client.send_goal_async(goal)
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
