"""ROS-independent known-free map routing policy."""
from collections import deque
import math
import numpy as np


def build_traversability(data, width, height, resolution, radius=0.55):
    grid = np.asarray(data, dtype=np.int16).reshape(height, width)
    blocked = grid != 0  # unknown and partially occupied are NOT traversable
    occupied = grid > 0
    cells = math.ceil(radius/resolution)
    padded = np.pad(occupied, cells, constant_values=True)
    for dy in range(-cells, cells+1):
        for dx in range(-cells, cells+1):
            if math.hypot(dx, dy)*resolution <= radius:
                blocked |= padded[cells+dy:cells+dy+height, cells+dx:cells+dx+width]
    return grid, blocked


def find_reachable_cells(blocked, start):
    height, width = blocked.shape
    sx, sy = start
    if not (0 <= sx < width and 0 <= sy < height) or blocked[sy, sx]:
        return []
    seen = np.zeros_like(blocked)
    queue = deque([(sx, sy)])
    seen[sy, sx] = True
    result = []
    while queue:
        x, y = queue.popleft()
        result.append((x, y))
        for nx, ny in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
            if 0 <= nx < width and 0 <= ny < height and not seen[ny, nx] and not blocked[ny, nx]:
                seen[ny, nx] = True
                queue.append((nx, ny))
    return result


def select_navigation_target(grid, blocked, start, goal, visits):
    cells = find_reachable_cells(blocked, start)
    if tuple(goal) in cells:
        return tuple(goal), False
    # Approach unknown boundaries from known-free space; never drive into unknown.
    unknown = grid < 0
    near_unknown = np.zeros_like(unknown)
    span = 12
    pad = np.pad(unknown, span, constant_values=True)
    for dy, dx in ((0, span), (0, -span), (span, 0), (-span, 0)):
        near_unknown |= pad[span+dy:span+dy+grid.shape[0], span+dx:span+dx+grid.shape[1]]
    candidates = [(x, y) for x, y in cells if near_unknown[y, x] and
                  math.hypot(x-start[0], y-start[1]) > 5]
    if not candidates:
        return None, True
    def score(cell):
        x, y = cell
        penalty = sum(count*max(0, 20-math.hypot(x-a, y-b)) for (a, b), count in visits.items())
        return math.hypot(x-goal[0], y-goal[1]) + 0.15*math.hypot(x-start[0], y-start[1]) + 3*penalty
    return min(candidates, key=score), True
