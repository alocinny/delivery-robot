"""Select a known-free goal facing an unexplored region of a SLAM grid."""

from collections import deque
from math import atan2, ceil, cos, floor, hypot, sin


def frontier_goal(cells, width, height, resolution, origin, robot, clearance, excluded):
    """Return (x, y, yaw) in the map frame, or None when no candidate remains."""
    if width < 3 or height < 3 or resolution <= 0 or len(cells) != width * height:
        return None
    ox, oy, yaw = origin
    c, s = cos(yaw), sin(yaw)
    dx, dy = robot[0] - ox, robot[1] - oy
    col, row = floor((c * dx + s * dy) / resolution), floor((-s * dx + c * dy) / resolution)
    if not (0 <= col < width and 0 <= row < height) or cells[row * width + col] != 0:
        return None

    margin = max(1, ceil(clearance / resolution))
    stride = max(1, ceil(0.15 / resolution))
    directions = ((1, 0), (0, 1), (-1, 0), (0, -1))
    queue = deque([(col, row)])
    seen = {row * width + col}
    checked = set()
    while queue:
        x, y = queue.popleft()
        for ux, uy in directions:
            nx, ny = x + ux, y + uy
            if not (0 <= nx < width and 0 <= ny < height):
                continue
            index = ny * width + nx
            if cells[index] == 0 and index not in seen:
                seen.add(index)
                queue.append((nx, ny))
            if cells[index] != -1:
                continue

            # Back off into known floor and point the sensor toward the frontier.
            for distance in range(margin, margin + 4 * stride, stride):
                tx, ty = x - ux * distance, y - uy * distance
                if not (margin <= tx < width - margin and margin <= ty < height - margin):
                    break
                if any(cells[(y - uy * step) * width + x - ux * step] != 0
                       for step in range(1, distance + 1)):
                    break
                if (tx, ty) in checked:
                    continue
                checked.add((tx, ty))
                gx, gy = (tx + 0.5) * resolution, (ty + 0.5) * resolution
                point = ox + c * gx - s * gy, oy + s * gx + c * gy
                if hypot(point[0] - robot[0], point[1] - robot[1]) < 0.65:
                    continue
                if any(hypot(point[0] - old_x, point[1] - old_y) < 0.55 for old_x, old_y in excluded):
                    continue
                if all(all(value == 0 for value in cells[r * width + tx - margin:
                                                         r * width + tx + margin + 1])
                       for r in range(ty - margin, ty + margin + 1)):
                    return *point, yaw + atan2(uy, ux)
    return None
