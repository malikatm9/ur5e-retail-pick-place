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


# Item shapes (half extents in base_link, items stand upright and unrotated).
ITEM_SHAPES = {
    "cereal_box": ("box", (0.095, 0.035, 0.125)),
    "glass_jar": ("cylinder", 0.0375),
    "pill_vial": ("cylinder", 0.015),
}


def surface_to_centre(name, centre):
    """Optical-axis depth between the point where the camera ray towards `centre`
    enters the item and the item centre itself (ray-box / ray-cylinder intersection)."""
    c = np.asarray(centre, dtype=float)
    ray = c - CAM_POS
    dist = float(np.linalg.norm(ray))
    d = ray / dist
    kind, size = ITEM_SHAPES[name]
    if kind == "box":
        h = np.asarray(size)
        t0 = -np.inf
        for i in range(3):
            if abs(d[i]) < 1e-9:
                continue
            a = (c[i] - h[i] - CAM_POS[i]) / d[i]
            b = (c[i] + h[i] - CAM_POS[i]) / d[i]
            t0 = max(t0, min(a, b))
    else:  # vertical cylinder: entry through the curved side
        o = CAM_POS - c
        qa = d[0] ** 2 + d[1] ** 2
        qb = 2 * (o[0] * d[0] + o[1] * d[1])
        qc = o[0] ** 2 + o[1] ** 2 - size ** 2
        t0 = (-qb - np.sqrt(max(qb * qb - 4 * qa * qc, 0.0))) / (2 * qa)
    return float((dist - t0) * (d @ R[:, 0]))


def locate_item(name, u, v, depth, iterations=3):
    """Pixel + surface depth -> item centre in base_link. The surface-to-centre offset
    depends on the viewing angle, so it is refined from the current estimate."""
    offset = surface_to_centre(name, pixel_to_world(u, v, depth + 0.05))
    for _ in range(iterations):
        centre = pixel_to_world(u, v, depth + offset)
        offset = surface_to_centre(name, centre)
    return pixel_to_world(u, v, depth + offset)
