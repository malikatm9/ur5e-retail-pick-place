"""Live item localisation: camera image + depth -> item positions in base_link."""
import os

import cv2
import numpy as np
import rclpy
import torch
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from sensor_msgs.msg import Image

from retail_perception import train_model as t
from retail_perception.camera_model import pixel_to_world

# Optical-axis depth from the visible surface (at the keypoint ray) to the item
# centre, from ray-box/cylinder intersection with this camera pose.
HALF_DEPTH = {"cereal_box": 0.064, "glass_jar": 0.040, "pill_vial": 0.014}


def median_depth(depth, u, v, r=3):
    patch = depth[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1]
    patch = patch[np.isfinite(patch) & (patch > 0.1)]
    return float(np.median(patch)) if patch.size else float("nan")


class ItemLocator(Node):
    def __init__(self):
        super().__init__("item_locator")
        self.declare_parameter("weights", os.path.expanduser("~/models/itemnet.pt"))
        self.model = t.ItemNet()
        self.model.load_state_dict(torch.load(self.get_parameter("weights").value))
        self.model.eval()
        self.depth = None
        self.pubs = {n: self.create_publisher(PoseStamped, f"/perception/{n}", 10) for n in t.NAMES}
        self.create_subscription(Image, "/shelf_camera/depth_image", self._on_depth, 1)
        self.create_subscription(Image, "/shelf_camera/image", self._on_rgb, 1)
        self.get_logger().info("item_locator ready")

    def _on_depth(self, msg):
        self.depth = np.frombuffer(bytes(msg.data), np.float32).reshape(msg.height, msg.width)

    def _on_rgb(self, msg):
        if self.depth is None:
            return
        rgb = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
        small = cv2.resize(rgb, (t.W, t.H))
        with torch.no_grad():
            pix = t.peak_decode(self.model(t.to_tensor([small]))).numpy()[0] * 2
        for k, name in enumerate(t.NAMES):
            u, v = int(round(pix[k, 0])), int(round(pix[k, 1]))
            if not (0 <= u < 640 and 0 <= v < 480):
                continue
            d = median_depth(self.depth, u, v)
            if not np.isfinite(d):
                continue
            p = pixel_to_world(u, v, d + HALF_DEPTH[name])
            out = PoseStamped()
            out.header.stamp = msg.header.stamp
            out.header.frame_id = "base_link"
            out.pose.position.x, out.pose.position.y, out.pose.position.z = (float(c) for c in p)
            out.pose.orientation.w = 1.0
            self.pubs[name].publish(out)


def main():
    rclpy.init()
    node = ItemLocator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
