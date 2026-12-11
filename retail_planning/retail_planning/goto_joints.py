import rclpy
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from rclpy.action import ActionClient
from rclpy.node import Node

GROUP = "ur_manipulator"
JOINTS = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]
ERROR_NAMES = {
    getattr(MoveItErrorCodes, n): n
    for n in dir(MoveItErrorCodes)
    if n.isupper() and isinstance(getattr(MoveItErrorCodes, n), int)
}


def build_goal(positions, execute):
    goal = MoveGroup.Goal()
    req = goal.request
    req.group_name = GROUP
    req.num_planning_attempts = 5
    req.allowed_planning_time = 10.0
    req.max_velocity_scaling_factor = 0.3
    req.max_acceleration_scaling_factor = 0.3
    req.start_state.is_diff = True
    constraints = Constraints()
    for name, value in zip(JOINTS, positions):
        jc = JointConstraint()
        jc.joint_name = name
        jc.position = float(value)
        jc.tolerance_above = 0.01
        jc.tolerance_below = 0.01
        jc.weight = 1.0
        constraints.joint_constraints.append(jc)
    req.goal_constraints = [constraints]
    goal.planning_options.plan_only = not execute
    goal.planning_options.planning_scene_diff.is_diff = True
    goal.planning_options.planning_scene_diff.robot_state.is_diff = True
    return goal


def main():
    rclpy.init()
    node = Node("goto_joints")
    log = node.get_logger()
    node.declare_parameter("positions", [0.5, -1.57, 1.57, -1.57, -1.57, 0.0])
    node.declare_parameter("execute", False)
    positions = list(node.get_parameter("positions").value)
    execute = node.get_parameter("execute").value
    client = ActionClient(node, MoveGroup, "/move_action")
    try:
        if not client.wait_for_server(timeout_sec=15.0):
            log.error("/move_action not available - is MoveIt running?")
            return
        send = client.send_goal_async(build_goal(positions, execute))
        rclpy.spin_until_future_complete(node, send)
        handle = send.result()
        if not handle.accepted:
            log.error("goal rejected by move_group")
            return
        res = handle.get_result_async()
        rclpy.spin_until_future_complete(node, res)
        code = res.result().result.error_code.val
        mode = "plan+execute" if execute else "plan only"
        log.info(f"joints={positions} ({mode}) -> {ERROR_NAMES.get(code, 'UNKNOWN')} ({code})")
    finally:
        node.destroy_node()
        rclpy.shutdown()
