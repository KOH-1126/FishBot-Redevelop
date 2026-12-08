"""Independent yaw reference from two stationary perpendicular walls."""
from dataclasses import dataclass
import math

import numpy as np

WALL_TOLERANCE_M = 0.025
LASER_FRAME = 'laser_link'
# The URDF mounts laser_link with +Z down. Mirror its planar y into a +Z-up plane.
LASER_Z_SIGN = -1


@dataclass(frozen=True)
class Corner:
    bearing: float
    position: np.ndarray
    normals: np.ndarray


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wall_candidates(points):
    """Find local line hypotheses from nearby beams, then retain distinct walls."""
    pairs = [(points[:-step], points[step:]) for step in (5, 12, 22)
             if len(points) > step]
    if not pairs:
        return []
    start = np.concatenate([left for left, _ in pairs])
    end = np.concatenate([right for _, right in pairs])
    directions = end - start
    lengths = np.linalg.norm(directions, axis=1)
    use = (lengths > 0.14) & (lengths < 0.95)
    if not use.any():
        return []
    normals = (directions[use] / lengths[use, None])[:, ::-1]
    normals[:, 0] *= -1
    distance = np.sum(start[use] * normals, axis=1)
    normals *= np.where(distance >= 0, 1, -1)[:, None]
    distance = np.abs(distance)
    # Explicit two-dimensional dot product avoids a large threaded BLAS call per scan.
    error = abs(points[:, 0] * normals[:, 0, None]
                + points[:, 1] * normals[:, 1, None] - distance[:, None])
    counts = np.count_nonzero(error <= WALL_TOLERANCE_M, axis=1)
    walls = []
    for index in np.argsort(-counts):
        if counts[index] < 14:
            break
        normal = normals[index]
        offset = distance[index]
        if any(normal @ axis > 0.98 and abs(offset - dist) < 0.11
               for axis, dist, _, _ in walls):
            continue
        support = points[error[index] <= WALL_TOLERANCE_M]
        center = support.mean(axis=0)
        _, _, vectors = np.linalg.svd(support - center, full_matrices=False)
        span = np.diff(np.quantile((support - center) @ vectors[0], [0.05, 0.95]))[0]
        if span < 0.35:
            continue
        normal = vectors[-1]
        if normal @ center < 0:
            normal = -normal
        offset = normal @ center
        if not 0.14 <= offset <= 2.0:
            continue
        walls.append((normal, offset, span, len(support)))
        if len(walls) >= 8:
            break
    return walls


def scan_points(scan):
    if scan.header.frame_id != LASER_FRAME:
        raise ValueError(f'需要 {LASER_FRAME} 的 /scan，收到 {scan.header.frame_id!r}。')
    ranges = np.asarray(scan.ranges)
    angles = scan.angle_min + np.arange(len(ranges)) * scan.angle_increment
    valid = (ranges >= max(scan.range_min, 0.14)) & (ranges <= min(scan.range_max, 3.5))
    return ranges[valid, None] * np.column_stack(
        (np.cos(angles[valid]), LASER_Z_SIGN * np.sin(angles[valid])))


def scan_corner(points):
    walls = wall_candidates(points)
    pairs = []
    for i, (first, d1, span1, count1) in enumerate(walls):
        for second, d2, span2, count2 in walls[i + 1:]:
            if abs(first @ second) > math.sin(math.radians(7)):
                continue
            position = np.linalg.solve(np.array([first, second]), [d1, d2])
            if np.linalg.norm(position) > 2.4:
                continue
            bisector = first + second
            bearing = math.atan2(bisector[1], bisector[0])
            # Favor two well-supported nearby walls over a short obstruction.
            score = min(count1, count2) * min(span1, span2) / np.linalg.norm(position)
            normals = sorted((first, second),
                             key=lambda n: wrap(math.atan2(n[1], n[0]) - bearing))
            pairs.append((score, Corner(bearing, position, np.array(normals))))
    if not pairs:
        return None
    return max(pairs, key=lambda pair: pair[0])[1]


def persistent_wall(clouds, normal, offset, required_frames):
    """Refit one wall from long, recurring support across stationary scans."""
    tangent = np.array([-normal[1], normal[0]])
    bins = {}
    for points in clouds:
        signed = points @ normal
        near = abs(signed - offset) < 0.018
        signed = signed[near]
        along = points[near] @ tangent
        cells = np.floor(along / 0.12).astype(int)
        for cell in np.unique(cells):
            same = cells == cell
            bins.setdefault(cell, []).append((np.median(along[same]), np.median(signed[same])))
    support = np.array([np.median(values, axis=0) for values in bins.values()
                        if len(values) >= required_frames])
    if len(support) < 6 or np.ptp(support[:, 0]) < 0.60:
        raise ValueError('长期稳定的墙线支撑不足，可能被柱子或走动的人遮挡。')
    points = support[:, :1] * tangent + support[:, 1:] * normal
    center = points.mean(axis=0)
    _, _, vectors = np.linalg.svd(points - center, full_matrices=False)
    wall_normal = vectors[-1]
    if wall_normal @ normal < 0:
        wall_normal = -wall_normal
    return wall_normal, float(wall_normal @ center), len(support)


def stable_corner(scans):
    clouds = []
    corners = []
    for scan in scans:
        points = scan_points(scan)
        corner = scan_corner(points)
        if corner is not None:
            corners.append(corner)
            clouds.append(points)
    if len(corners) < max(4, math.ceil(0.6 * len(scans))):
        raise ValueError(f'墙角检测不足（{len(corners)}/{len(scans)} 帧），需要两面清晰的墙。')
    reference = corners[0].bearing
    angles = np.array([wrap(c.bearing - reference) for c in corners])
    position = np.array([c.position for c in corners])
    median = float(np.median(angles))
    center = np.median(position, axis=0)
    good = (abs(angles - median) < math.radians(1.5)) & (
        np.linalg.norm(position - center, axis=1) < 0.045)
    if np.count_nonzero(good) < max(4, math.ceil(0.6 * len(scans))):
        raise ValueError('停稳扫描中的墙角位置或朝向不一致。')
    good_clouds = [cloud for cloud, valid in zip(clouds, good) if valid]
    good_normals = np.array([corner.normals for corner, valid in zip(corners, good) if valid])
    seed_normals = np.median(good_normals, axis=0)
    seed_normals /= np.linalg.norm(seed_normals, axis=1, keepdims=True)
    required_frames = max(3, math.ceil(0.6 * len(good_clouds)))
    walls = [persistent_wall(good_clouds, normal, normal @ center, required_frames)
             for normal in seed_normals]
    normals = np.array([wall[0] for wall in walls])
    if abs(normals[0] @ normals[1]) > math.sin(math.radians(7)):
        raise ValueError('持久墙线的夹角与近似垂直的墙角不符。')
    intersection = np.linalg.solve(normals, [wall[1] for wall in walls])
    bisector = normals.sum(axis=0)
    return Corner(math.atan2(bisector[1], bisector[0]), intersection, normals), {
        'valid_scans': int(np.count_nonzero(good)), 'total_scans': len(scans),
        'bearing_spread_deg': math.degrees(float(np.ptp(angles[good]))),
        'persistent_wall_cells': [wall[2] for wall in walls],
    }


def yaw_change(before, after):
    angle = wrap(before.bearing - after.bearing)
    cosine, sine = math.cos(angle), math.sin(angle)
    rotation = np.array([[cosine, -sine], [sine, cosine]])
    translation = float(np.linalg.norm(before.position - rotation @ after.position))
    return angle, translation
