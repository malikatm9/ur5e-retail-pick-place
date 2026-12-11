import rclpy
from geometry_msgs.msg import Pose
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import (
    Constraints,
    MoveItErrorCodes,
    OrientationConstraint,
    PositionConstraint,
)
from rclpy.action import ActionClient
from rclpy.node import Node
from shape_msgs.msg import SolidPrimitive

GROUP = "ur_manipulator"
FRAME = "base_link"
LINK = "tool0"
# Tool z-axis along +x (pointing at the shelf), tool x-axis pointing down:
# a +90 degree rotation about y, as quaternion (x, y, z, w).
ORIENTATION = (0.0, 0.7071068, 0.0, 0.7071068)

ERROR_NAMES = {
    getattr(MoveItErrorCodes, name): name
    for name in dir(MoveItErrorCodes)
    if name.isupper() and isinstance(getattr(MoveItErrorCodes, name), int)
}


def build_goal(x, y, z, execute, quat=ORIENTATION):
    goal = MoveGroup.Goal()
    request = goal.request
    request.group_name = GROUP
    request.start_state.is_diff = True
    request.num_planning_attempts = 5
    request.allowed_planning_time = 10.0
    request.max_velocity_scaling_factor = 0.3
    request.max_acceleration_scaling_factor = 0.3

    # Position: tool0 must end inside a 5 mm sphere around (x, y, z).
    position = PositionConstraint()
    position.header.frame_id = FRAME
    position.link_name = LINK
    region = SolidPrimitive()
    region.type = SolidPrimitive.SPHERE
    region.dimensions = [0.005]
    position.constraint_region.primitives = [region]
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = x, y, z
    pose.orientation.w = 1.0
    position.constraint_region.primitive_poses = [pose]
    position.weight = 1.0

    # Orientation: tool0 must match ORIENTATION within 0.1 rad per axis.
    orientation = OrientationConstraint()
    orientation.header.frame_id = FRAME
    orientation.link_name = LINK
    (
        orientation.orientation.x,
        orientation.orientation.y,
        orientation.orientation.z,
        orientation.orientation.w,
    ) = quat
    orientation.absolute_x_axis_tolerance = 0.1
    orientation.absolute_y_axis_tolerance = 0.1
    orientation.absolute_z_axis_tolerance = 0.1
    orientation.weight = 1.0

    constraints = Constraints()
    constraints.position_constraints = [position]
    constraints.orientation_constraints = [orientation]
    request.goal_constraints = [constraints]

    goal.planning_options.plan_only = not execute
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def main():
    rclpy.init()
    node = Node("goto_pose")
    log = node.get_logger()
    node.declare_parameter("x", 0.38)
    node.declare_parameter("y", 0.0)
    node.declare_parameter("z", 0.45)
    node.declare_parameter("execute", False)
    node.declare_parameter("qx", ORIENTATION[0])
    node.declare_parameter("qy", ORIENTATION[1])
    node.declare_parameter("qz", ORIENTATION[2])
    node.declare_parameter("qw", ORIENTATION[3])
    x = node.get_parameter("x").value
    y = node.get_parameter("y").value
    z = node.get_parameter("z").value
    execute = node.get_parameter("execute").value

    client = ActionClient(node, MoveGroup, "/move_action")
    try:
        if not client.wait_for_server(timeout_sec=15.0):
            log.error("/move_action not available - is MoveIt running?")
            return
        quat = tuple(node.get_parameter(n).value for n in ("qx", "qy", "qz", "qw"))
        send_future = client.send_goal_async(build_goal(x, y, z, execute, quat))
        rclpy.spin_until_future_complete(node, send_future)
        handle = send_future.result()
        if not handle.accepted:
            log.error("goal rejected by move_group")
            return
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future)
        code = result_future.result().result.error_code.val
        name = ERROR_NAMES.get(code, "UNKNOWN")
        mode = "plan+execute" if execute else "plan only"
        log.info(f"goal x={x:.3f} y={y:.3f} z={z:.3f} ({mode}) -> {name} ({code})")
        ec = result_future.result().result.error_code
        log.info(f"message={ec.message!r} source={ec.source!r}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
