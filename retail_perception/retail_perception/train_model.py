"""Train a small heatmap network that finds the three shelf items in the camera image."""
import json
import os
import random

import cv2
import numpy as np
import torch
import torch.nn as nn

DATA = os.path.expanduser("~/dataset")
OUT = os.path.expanduser("~/models")
NAMES = ["cereal_box", "glass_jar", "pill_vial"]
W, H = 320, 240          # network input size
STRIDE = 4               # heatmap resolution = input / STRIDE
SIGMA = 2.0              # Gaussian blob width in heatmap pixels


def block(cin, cout):
    return nn.Sequential(nn.Conv2d(cin, cout, 3, padding=1), nn.BatchNorm2d(cout), nn.ReLU())


class ItemNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.net = nn.Sequential(
            block(3, 16), nn.MaxPool2d(2),
            block(16, 32), nn.MaxPool2d(2),
            block(32, 64), block(64, 64),
            block(64, 64),
            nn.Conv2d(64, len(NAMES), 1),
        )

    def forward(self, x):
        return self.net(x)


def load_samples():
    samples = []
    for f in sorted(os.listdir(DATA)):
        if not f.endswith(".json"):
            continue
        tag = f[:-5]
        img = cv2.imread(f"{DATA}/{tag}.png")
        img = cv2.cvtColor(cv2.resize(img, (W, H)), cv2.COLOR_BGR2RGB)
        lab = json.load(open(f"{DATA}/{f}"))
        pix = np.array([lab[n]["pixel"] for n in NAMES], dtype=np.float32) * (W / 640.0)
        samples.append((img, pix))
    return samples


def make_target(pix):
    hh, ww = H // STRIDE, W // STRIDE
    ys, xs = np.mgrid[0:hh, 0:ww]
    target = np.zeros((len(NAMES), hh, ww), dtype=np.float32)
    for k, (u, v) in enumerate(pix):
        cx, cy = u / STRIDE, v / STRIDE
        target[k] = np.exp(-((xs - cx) ** 2 + (ys - cy) ** 2) / (2 * SIGMA ** 2))
    return target


def augment(img):
    img = img.astype(np.float32)
    img = img * random.uniform(0.8, 1.2) + random.uniform(-20, 20)
    img = img + np.random.randn(*img.shape).astype(np.float32) * 3.0
    return np.clip(img, 0, 255)


def to_tensor(imgs):
    return torch.from_numpy(np.stack(imgs)).permute(0, 3, 1, 2).float() / 255.0


def soft_argmax(heat):
    """heat: (B, K, h, w) logits -> pixel centres (B, K, 2) in network-input pixels."""
    b, k, h, w = heat.shape
    p = torch.softmax(heat.reshape(b, k, -1), dim=-1).reshape(b, k, h, w)
    ys = torch.arange(h, dtype=torch.float32).view(1, 1, h, 1)
    xs = torch.arange(w, dtype=torch.float32).view(1, 1, 1, w)
    return torch.stack([(p * xs).sum((2, 3)), (p * ys).sum((2, 3))], dim=-1) * STRIDE


def peak_decode(heat, radius=3):
    """heat: (B, K, h, w) logits -> pixel centres (B, K, 2): weighted mean around the peak."""
    b, k, h, w = heat.shape
    prob = torch.sigmoid(heat)
    out = torch.zeros(b, k, 2)
    for i in range(b):
        for j in range(k):
            m = prob[i, j]
            idx = int(torch.argmax(m))
            py, px = divmod(idx, w)
            y0, y1 = max(py - radius, 0), min(py + radius + 1, h)
            x0, x1 = max(px - radius, 0), min(px + radius + 1, w)
            win = m[y0:y1, x0:x1]
            ys = torch.arange(y0, y1, dtype=torch.float32).view(-1, 1)
            xs = torch.arange(x0, x1, dtype=torch.float32).view(1, -1)
            total = win.sum() + 1e-9
            out[i, j, 0] = (win * xs).sum() / total
            out[i, j, 1] = (win * ys).sum() / total
    return out * STRIDE


def main():
    random.seed(0)
    torch.manual_seed(0)
    samples = load_samples()
    random.shuffle(samples)
    split = int(len(samples) * 0.8)
    train, val = samples[:split], samples[split:]
    print(f"{len(train)} train, {len(val)} validation samples")

    model = ItemNet()
    opt = torch.optim.Adam(model.parameters(), lr=2e-3)
    val_x = to_tensor([s[0] for s in val])
    val_pix = torch.from_numpy(np.stack([s[1] for s in val]))

    best = 1e9
    os.makedirs(OUT, exist_ok=True)
    epochs = 60
    sched = torch.optim.lr_scheduler.CosineAnnealingLR(opt, T_max=epochs)
    for epoch in range(1, epochs + 1):
        model.train()
        random.shuffle(train)
        total = 0.0
        for i in range(0, len(train), 8):
            batch = train[i:i + 8]
            x = to_tensor([augment(s[0]) for s in batch])
            y = torch.from_numpy(np.stack([make_target(s[1]) for s in batch]))
            loss = ((torch.sigmoid(model(x)) - y) ** 2 * (1 + 20 * y)).mean()
            opt.zero_grad()
            loss.backward()
            opt.step()
            total += loss.item() * len(batch)
        sched.step()
        model.eval()
        with torch.no_grad():
            pred = peak_decode(model(val_x))
            err = (pred - val_pix).norm(dim=-1)          # pixels at 320 width
            mean_err = float(err.mean()) * 2             # report in 640-wide pixels
        if mean_err < best:
            best = mean_err
            torch.save(model.state_dict(), f"{OUT}/itemnet.pt")
        if epoch % 5 == 0 or epoch == 1:
            print(f"epoch {epoch:2d}  loss {total / len(train):.5f}  val pixel error {mean_err:.1f}  best {best:.1f}")
    print(f"best validation pixel error: {best:.1f} px (640x480 scale), saved to {OUT}/itemnet.pt")


if __name__ == "__main__":
    main()
