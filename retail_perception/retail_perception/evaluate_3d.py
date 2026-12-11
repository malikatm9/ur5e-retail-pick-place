"""Evaluate the 3D error of the network: predicted pixel + depth -> base_link position."""
import json
import os
import random
import sys

import numpy as np
import torch

from retail_perception import train_model as t
from retail_perception.camera_model import pixel_to_world

DATA = t.DATA
# half of each item's extent along the camera's viewing direction (approximate)
HALF_DEPTH = {"cereal_box": 0.05, "glass_jar": 0.0375, "pill_vial": 0.015}


def median_depth(depth, u, v, r=3):
    patch = depth[max(v - r, 0):v + r + 1, max(u - r, 0):u + r + 1]
    patch = patch[np.isfinite(patch) & (patch > 0.1)]
    return float(np.median(patch)) if patch.size else float("nan")


def main():
    random.seed(0)
    tags = sorted(f[:-5] for f in os.listdir(DATA) if f.endswith(".json"))
    # same split as train_model.main(): shuffle the (img, pix) list, take the last 20%
    order = list(range(len(tags)))
    random.shuffle(order)
    val_tags = [tags[i] for i in order[int(len(tags) * 0.8):]]

    model = t.ItemNet()
    model.load_state_dict(torch.load(os.path.expanduser("~/models/itemnet.pt")))
    model.eval()

    errors = {n: [] for n in t.NAMES}
    for tag in val_tags:
        import cv2
        img = cv2.cvtColor(cv2.resize(cv2.imread(f"{DATA}/{tag}.png"), (t.W, t.H)), cv2.COLOR_BGR2RGB)
        with torch.no_grad():
            pix = t.peak_decode(model(t.to_tensor([img]))).numpy()[0] * 2
        depth = np.load(f"{DATA}/{tag}_depth.npz")["depth"].astype(float)
        label = json.load(open(f"{DATA}/{tag}.json"))
        for k, name in enumerate(t.NAMES):
            u, v = int(round(pix[k, 0])), int(round(pix[k, 1]))
            if not (0 <= u < 640 and 0 <= v < 480):
                continue
            d = median_depth(depth, u, v)
            if not np.isfinite(d):
                continue
            est = pixel_to_world(u, v, d + HALF_DEPTH[name])
            errors[name].append(np.linalg.norm(est - np.array(label[name]["world"])))
    for name, e in errors.items():
        e = np.array(e) * 1000
        print(f"{name}: n={len(e)} mean {e.mean():.1f} mm  median {np.median(e):.1f} mm  max {e.max():.1f} mm")


if __name__ == "__main__":
    main()
