"""Vision-guided obstacle detection from the NAO's lower head camera (CameraBottom), pure Python.

How it works, once per walking stride:

1. The camera frame (BGRA bytes) is averaged in 16 x 16 pixel blocks. This smooths floor textures such as parquet,
   tiles and carpet weave.
2. Each block's centre ray goes from the camera's real pose (position and orientation) to the floor plane (z = 0).
   This gives the floor point the block would show if nothing stood there.
3. Blocks the house map already explains are dropped:
   - the point lies in or behind mapped furniture or a wall, or
   - the point is outside the house.
4. The remaining blocks are grouped by the floor material the map puts at their point (room floor or carpet). Each
   material's appearance is estimated from this frame alone: the median chromaticity and brightness of its blocks.
   No learning or state carries between frames, and an obstacle covering less than half of a material's visible
   floor cannot shift the estimate.
5. A block whose colour is far from its material's floor colour is an outlier, i.e. something standing on the floor.
   Chromaticity is compared tightly and brightness loosely, so shadows (which only darken) are not mistaken for
   obstacles.
6. Outliers inside the walking corridor (the robot's width plus a margin, up to LOOK_AHEAD_M ahead) are clustered.
   The nearest group of at least MIN_BLOCKS blocks is reported; a group smaller than CLEAR_BLOCKS must also hold one
   block clearly off the floor (STRONG_RATIO), so texture knots just past the tolerance are not obstacles. Since an object's pixels project beyond its base,
   the nearest outlier marks its foot, which is the distance that matters.
"""
from __future__ import annotations

import math

BLOCK = 16                  # pixels per averaged block side
SAMPLE = 4                  # sample every 4th pixel inside a block (16 samples per block)
CORRIDOR_HALF_M = 0.18      # half width of the walking corridor (NAO shoulders ~0.27 m wide + margin)
LOOK_AHEAD_M = 1.2          # corridor checked ahead: a long stride (0.45 m) + body + stopping margin always lands inside it
MIN_BLOCKS = 3              # outlier blocks needed before something counts as an obstacle (noise rejection)
# A small cluster (fewer than CLEAR_BLOCKS) must also hold one block that is clearly off the floor (chroma at least
# STRONG_RATIO x its tolerance, or off in brightness). Live (2026-12-04, office doorway): three reddish knots in the dark
# parquet texture sat at 1.16x the chroma tolerance and were mapped as an obstacle that blocked every route to table 4.
CLEAR_BLOCKS, STRONG_RATIO = 6, 1.6
# Per-material chroma tolerance where the default is too tight for the texture. Dark strip parquet (bedroom) mixes grey
# and reddish planks: on clear floor in two live frames (2026-12-04) the block chroma distance from the frame median
# reached 0.052 and 0.061 (p99 0.038 / 0.042), which the default 0.045 flagged as obstacles at the bedroom door.
MATERIAL_CHROMA_TOL = {"parquet_dark": 0.07}
CHROMA_TOL = 0.045          # chromaticity distance beyond the material's spread that marks an outlier
BRIGHT_RATIO = (0.35, 2.2)  # brightness may vary this much (shadows, highlights) before it alone marks an outlier
MAX_RANGE_M = 2.0           # ignore floor points farther than this (too few pixels, too much perspective)
EDGE_MARGIN_M = 0.08        # a block this close to a floor-material boundary (rug edge, doorway) mixes two floors: skipped


def block_colours(image, width, height, block=BLOCK, sample=SAMPLE):
    """{(bu, bv): (r, g, b)} block means (0..1) of a BGRA frame."""
    out = {}
    for bv in range(height // block):
        for bu in range(width // block):
            r = g = b = n = 0
            for y in range(bv * block + sample // 2, (bv + 1) * block, sample):
                row = y * width * 4
                for x in range(bu * block + sample // 2, (bu + 1) * block, sample):
                    i = row + x * 4
                    b += image[i]; g += image[i + 1]; r += image[i + 2]; n += 1
            out[(bu, bv)] = (r / n / 255.0, g / n / 255.0, b / n / 255.0)
    return out


def pixel_ray(u, v, width, height, hfov):
    """Direction of pixel (u, v) in the camera frame (Webots R2023+: x forward, y left, z up)."""
    f = (width / 2.0) / math.tan(hfov / 2.0)
    return 1.0, -(u - width / 2.0) / f, -(v - height / 2.0) / f


def ground_point(cam_pos, R, ray, floor_z=0.0):
    """World (x, y) where a camera-frame ray meets the floor, or None if it points at or above the horizon.
    R is the row-major 3x3 world orientation of the camera."""
    dx = R[0] * ray[0] + R[1] * ray[1] + R[2] * ray[2]
    dy = R[3] * ray[0] + R[4] * ray[1] + R[5] * ray[2]
    dz = R[6] * ray[0] + R[7] * ray[1] + R[8] * ray[2]
    if dz >= -1e-3:
        return None
    t = (floor_z - cam_pos[2]) / dz
    return cam_pos[0] + t * dx, cam_pos[1] + t * dy


def project_point(cam_pos, R, point, width, height, hfov):
    """Pixel (u, v) where a world point appears in the camera image, or None when it is behind the camera."""
    d = (point[0] - cam_pos[0], point[1] - cam_pos[1], point[2] - cam_pos[2])
    x = R[0] * d[0] + R[3] * d[1] + R[6] * d[2]
    y = R[1] * d[0] + R[4] * d[1] + R[7] * d[2]
    z = R[2] * d[0] + R[5] * d[1] + R[8] * d[2]
    if x <= 1e-6:
        return None
    f = (width / 2.0) / math.tan(hfov / 2.0)
    return width / 2.0 - f * y / x, height / 2.0 - f * z / x


def _chroma(c):
    s = c[0] + c[1] + c[2]
    if s <= 1e-6:
        return (1 / 3, 1 / 3), 0.0
    return (c[0] / s, c[1] / s), s / 3.0


def _median(values):
    v = sorted(values); n = len(v)
    return v[n // 2] if n % 2 else 0.5 * (v[n // 2 - 1] + v[n // 2])


def _segment_hits_box(x0, y0, x1, y1, o, pad=0.0):
    """Does the segment (x0, y0)-(x1, y1) pass through the axis-aligned box o (inflated by pad)? Slab test."""
    lo_x, hi_x = o["x"] - o["sx"] / 2 - pad, o["x"] + o["sx"] / 2 + pad
    lo_y, hi_y = o["y"] - o["sy"] / 2 - pad, o["y"] + o["sy"] / 2 + pad
    t0, t1 = 0.0, 1.0
    for p, d, lo, hi in ((x0, x1 - x0, lo_x, hi_x), (y0, y1 - y0, lo_y, hi_y)):
        if abs(d) < 1e-12:
            if p < lo or p > hi:
                return False
        else:
            a, b = (lo - p) / d, (hi - p) / d
            if a > b: a, b = b, a
            t0, t1 = max(t0, a), min(t1, b)
            if t0 > t1:
                return False
    return True


def _segments_cross(a, b, c, d):
    def orient(p, q, r): return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    o1, o2, o3, o4 = orient(a, b, c), orient(a, b, d), orient(c, d, a), orient(c, d, b)
    return (o1 > 0) != (o2 > 0) and (o3 > 0) != (o4 > 0)


def explained_by_map(robot_xy, point, obstacles, walls, house_size, pad=0.06):
    """True when the floor point is hidden or occupied according to the map: outside the house, inside or behind a
    mapped obstacle, or on the far side of a wall. Such a block cannot reveal an unknown obstacle."""
    x, y = point
    if not (0.0 <= x <= house_size[0] and 0.0 <= y <= house_size[1]):
        return True
    for o in obstacles:
        if _segment_hits_box(robot_xy[0], robot_xy[1], x, y, o, pad):
            return True
    for x1, y1, x2, y2 in walls:
        if _segments_cross(robot_xy, point, (x1, y1), (x2, y2)):
            return True
    return False


def scan(image, width, height, hfov, cam_pos, cam_R, robot_pose, obstacles, walls, house_size, material_at):
    """Analyse one frame. robot_pose = (x, y, yaw_deg). material_at(x, y) -> floor material key (or None = unknown).

    Returns {"obstacle": None | {"distance_m", "x", "y", "lateral_m", "blocks"}, "clear_m": free corridor length,
             "floor_blocks": int, "outliers": int}."""
    rx, ry, yaw = robot_pose
    c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
    blocks = block_colours(image, width, height)
    samples = []                                         # (forward, lateral, x, y, material, chroma, brightness)
    for (bu, bv), colour in blocks.items():
        ray = pixel_ray((bu + 0.5) * BLOCK, (bv + 0.5) * BLOCK, width, height, hfov)
        p = ground_point(cam_pos, cam_R, ray)
        if p is None:
            continue
        dx, dy = p[0] - rx, p[1] - ry
        forward, lateral = dx * c + dy * s, -dx * s + dy * c
        if forward <= 0.05 or math.hypot(dx, dy) > MAX_RANGE_M:
            continue
        if explained_by_map((rx, ry), p, obstacles, walls, house_size):
            continue
        material = material_at(p[0], p[1])
        if material is None or any(material_at(p[0] + ex, p[1] + ey) != material for ex, ey in
                                   ((EDGE_MARGIN_M, 0), (-EDGE_MARGIN_M, 0), (0, EDGE_MARGIN_M), (0, -EDGE_MARGIN_M))):
            continue
        chroma, bright = _chroma(colour)
        samples.append((forward, lateral, p[0], p[1], material, chroma, bright))
    by_material = {}
    for smp in samples:
        by_material.setdefault(smp[4], []).append(smp)
    model = {}
    for material, group in by_material.items():
        if len(group) < 6:                               # too little of this floor in view to know what it looks like
            continue
        cr, cg = _median([g[5][0] for g in group]), _median([g[5][1] for g in group])
        spread = _median([math.hypot(g[5][0] - cr, g[5][1] - cg) for g in group])
        model[material] = (cr, cg, spread, _median([g[6] for g in group]))
    outliers = []
    for forward, lateral, x, y, material, chroma, bright in samples:
        if material not in model:
            continue
        cr, cg, spread, b0 = model[material]
        tol = max(MATERIAL_CHROMA_TOL.get(material, CHROMA_TOL), 3.0 * spread)
        strength = math.hypot(chroma[0] - cr, chroma[1] - cg) / tol
        bright_off = b0 > 1e-3 and not (BRIGHT_RATIO[0] <= bright / b0 <= BRIGHT_RATIO[1])
        if strength > 1.0 or bright_off:
            outliers.append((forward, lateral, x, y, math.inf if bright_off else strength))
    corridor = sorted(o for o in outliers if abs(o[1]) <= CORRIDOR_HALF_M and o[0] <= LOOK_AHEAD_M)
    obstacle = None
    for k, first in enumerate(corridor):
        group = [o for o in corridor[k:] if o[0] - first[0] <= 0.25 and abs(o[1] - first[1]) <= 0.25]
        if len(group) >= MIN_BLOCKS and (len(group) >= CLEAR_BLOCKS or max(g[4] for g in group) >= STRONG_RATIO):
            obstacle = {"distance_m": round(first[0], 3), "x": round(sum(g[2] for g in group) / len(group), 3),
                        "y": round(sum(g[3] for g in group) / len(group), 3),
                        "lateral_m": round(sum(g[1] for g in group) / len(group), 3), "blocks": len(group)}
            break
    return {"obstacle": obstacle, "clear_m": obstacle["distance_m"] if obstacle else LOOK_AHEAD_M,
            "floor_blocks": len(samples), "outliers": len(outliers)}
