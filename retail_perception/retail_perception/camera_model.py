"""Camera model for the fixed shelf camera, copied from retail_shelf.sdf."""
import numpy as np

CAM_POS = np.array([0.0, 0.45, 0.70])  # world frame, identical to base_link
PITCH, YAW = 0.342, -0.695             # radians, Gazebo roll-pitch-yaw order
WIDTH, HEIGHT, HFOV = 640, 480, 1.2
FX = (WIDTH / 2) / np.tan(HFOV / 2)    # square pixels, so fy == fx
CX, CY = WIDTH / 2, HEIGHT / 2


def _rotation():
    cy, sy = np.cos(YAW), np.sin(YAW)
    cp, sp = np.cos(PITCH), np.sin(PITCH)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return rz @ ry


# Columns are the camera axes in the world frame: forward (x), left (y), up (z).
R = _rotation()


def project(point):
    """World point -> (u, v, depth). Depth is the distance along the optical axis."""
    xc, yc, zc = R.T @ (np.asarray(point, dtype=float) - CAM_POS)
    return float(CX - FX * yc / xc), float(CY - FX * zc / xc), float(xc)


def pixel_to_world(u, v, depth):
    """Pixel plus depth along the optical axis -> world point (same as base_link)."""
    xc = depth
    yc = -(u - CX) * depth / FX
    zc = -(v - CY) * depth / FX
    return CAM_POS + R @ np.array([xc, yc, zc])


def bbox(center, size):
    """Pixel bounding box [u0, v0, u1, v1] of an axis-aligned box."""
    cx, cy, cz = center
    corners = [
        (cx + sx * size[0] / 2, cy + sy * size[1] / 2, cz + sz * size[2] / 2)
        for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)
    ]
    uv = np.array([project(c)[:2] for c in corners])
    return [float(uv[:, 0].min()), float(uv[:, 1].min()),
            float(uv[:, 0].max()), float(uv[:, 1].max())]
