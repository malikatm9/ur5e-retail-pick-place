import os
import xml.etree.ElementTree as ET

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive

# base_link coincides with the Gazebo world frame (arm spawned at the origin,
# unrotated), checked with: ros2 run tf2_ros tf2_echo world base_link
FRAME = "base_link"


def read_position(element):
    """Return [x, y, z] from the <pose> child of an SDF element (zeros if absent)."""
    pose = element.find("pose")
    if pose is None:
        return [0.0, 0.0, 0.0]
    x, y, z, roll, pitch, yaw = (float(v) for v in pose.text.split())
    if roll or pitch or yaw:
        raise ValueError("rotated poses are not supported yet")
    return [x, y, z]


def make_primitive(collision):
    """Build a MoveIt SolidPrimitive from an SDF <collision>, or None if unsupported."""
    geometry = collision.find("geometry")
    box = geometry.find("box")
    cylinder = geometry.find("cylinder")
    primitive = SolidPrimitive()
    if box is not None:
        primitive.type = SolidPrimitive.BOX
        primitive.dimensions = [float(v) for v in box.find("size").text.split()]
    elif cylinder is not None:
        primitive.type = SolidPrimitive.CYLINDER
        # MoveIt order for a cylinder: [height, radius]
        primitive.dimensions = [
            float(cylinder.find("length").text),
            float(cylinder.find("radius").text),
        ]
    else:
        return None  # e.g. the ground plane
    return primitive


def collision_objects_from_world(sdf_path):
    world = ET.parse(sdf_path).getroot().find("world")
    objects = []
    for model in world.findall("model"):
        model_name = model.get("name")
        try:
            model_pos = read_position(model)
        except ValueError:
            print(f"skipping rotated model {model_name} (not a collision obstacle)")
            continue
        for link in model.findall("link"):
            link_pos = read_position(link)
            collisions = link.findall("collision")
            for collision in collisions:
                primitive = make_primitive(collision)
                if primitive is None:
                    continue
                pos = [sum(v) for v in zip(model_pos, link_pos, read_position(collision))]
                obj = CollisionObject()
                obj.header.frame_id = FRAME
                if len(collisions) == 1:
                    obj.id = model_name
                else:
                    obj.id = f"{model_name}/{collision.get('name')}"
                obj.primitives = [primitive]
                pose = Pose()
                pose.position.x, pose.position.y, pose.position.z = pos
                pose.orientation.w = 1.0
                obj.primitive_poses = [pose]
                obj.operation = CollisionObject.ADD
                objects.append(obj)
    return objects


def main():
    rclpy.init()
    node = rclpy.create_node("scene_setup")
    log = node.get_logger()

    sdf_path = os.path.join(
        get_package_share_directory("retail_sim"), "worlds", "retail_shelf.sdf"
    )
    objects = collision_objects_from_world(sdf_path)
    log.info(f"Read {len(objects)} collision objects from {sdf_path}")
    for obj in objects:
        p = obj.primitive_poses[0].position
        log.info(f"  {obj.id}: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}")

    client = node.create_client(ApplyPlanningScene, "/apply_planning_scene")
    # Long wait so this can be started together with the simulation.
    if not client.wait_for_service(timeout_sec=120.0):
        log.error("/apply_planning_scene not available - is MoveIt running?")
        node.destroy_node()
        rclpy.shutdown()
        return

    request = ApplyPlanningScene.Request()
    request.scene = PlanningScene()
    request.scene.is_diff = True
    request.scene.world.collision_objects = objects

    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    result = future.result()
    log.info(f"apply_planning_scene success={result is not None and result.success}")

    node.destroy_node()
    rclpy.shutdown()
