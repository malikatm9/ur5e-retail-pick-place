"""Collect labelled camera frames by moving the shelf items around in Gazebo."""
import json
import os
import random
import subprocess
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image

from retail_perception.camera_model import bbox, project

WORLD = "retail_world"
OUT = os.path.expanduser("~/dataset")
Y_RANGE = (-0.20, 0.20)  # keeps the whole cereal box inside the image
# resting z of the centre, size (x, y, z), allowed x range on the board
ITEMS = {
    "cereal_box": {"z": 0.226, "size": (0.19, 0.07, 0.25), "xr": (0.70, 0.77)},
    "glass_jar": {"z": 0.461, "size": (0.075, 0.075, 0.12), "xr": (0.70, 0.80)},
    "pill_vial": {"z": 0.681, "size": (0.03, 0.03, 0.06), "xr": (0.68, 0.82)},
}
HOME_X, HOME_Y = 0.74, 0.0


def set_pose(name, x, y, z):
    request = (f'name: "{name}" position: {{x: {x:.4f} y: {y:.4f} z: {z:.4f}}} '
               'orientation: {w: 1}')
    for _ in range(3):
        result = subprocess.run(
            ["gz", "service", "-s", f"/world/{WORLD}/set_pose",
             "--reqtype", "gz.msgs.Pose", "--reptype", "gz.msgs.Boolean",
             "--timeout", "3000", "--req", request],
            capture_output=True, text=True,
        )
        if "true" in result.stdout:
            return True
        print(f"set_pose {name} attempt failed: {result.stdout.strip()!r} {result.stderr.strip()!r}")
        time.sleep(0.5)
    return False


class Grabber(Node):
    def __init__(self):
        super().__init__("dataset_grabber")
        self.rgb = None
        self.depth = None
        self.n_rgb = 0
        self.n_depth = 0
        self.create_subscription(Image, "/shelf_camera/image", self._on_rgb, 1)
        self.create_subscription(Image, "/shelf_camera/depth_image", self._on_depth, 1)

    def _on_rgb(self, msg):
        self.rgb, self.n_rgb = msg, self.n_rgb + 1

    def _on_depth(self, msg):
        self.depth, self.n_depth = msg, self.n_depth + 1

    def fresh(self, frames=2, timeout=20.0):
        """Wait until `frames` new messages have arrived on both streams."""
        start_rgb, start_depth = self.n_rgb, self.n_depth
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)
            if self.n_rgb >= start_rgb + frames and self.n_depth >= start_depth + frames:
                return True
        return False


def main():
    rclpy.init()
    node = Grabber()
    node.declare_parameter("count", 5)
    count = node.get_parameter("count").value
    os.makedirs(OUT, exist_ok=True)
    first = len([f for f in os.listdir(OUT) if f.endswith(".json")])
    try:
        for i in range(first, first + count):
            label = {}
            for name, item in ITEMS.items():
                x = random.uniform(*item["xr"])
                y = random.uniform(*Y_RANGE)
                z = item["z"]
                if not set_pose(name, x, y, z):
                    node.get_logger().error(f"set_pose failed for {name}")
                    return
                u, v, depth = project((x, y, z))
                label[name] = {
                    "world": [x, y, z],
                    "pixel": [u, v],
                    "cam_depth": depth,
                    "bbox": bbox((x, y, z), item["size"]),
                }
            time.sleep(1.5)
            if not node.fresh():
                node.get_logger().error("no fresh camera frames - is the bridge running?")
                return
            m = node.rgb
            rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, 3)
            d = node.depth
            depth = np.frombuffer(bytes(d.data), np.float32).reshape(d.height, d.width)
            tag = f"{i:04d}"
            cv2.imwrite(f"{OUT}/{tag}.png", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR))
            np.savez_compressed(f"{OUT}/{tag}_depth.npz", depth=depth.astype(np.float16))
            with open(f"{OUT}/{tag}.json", "w") as f:
                json.dump(label, f)
            node.get_logger().info(f"saved sample {tag}")
    finally:
        for name, item in ITEMS.items():
            set_pose(name, HOME_X, HOME_Y, item["z"])
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
