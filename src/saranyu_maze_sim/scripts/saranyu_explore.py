"""
saranyu_explore: frontier exploration helpers (plain Python + numpy, no ROS).

Used by explorer.py. Path planning itself is done by the team's AStarPlanner
(team_astar.py, unchanged); this module only prepares its obstacle mask, finds
frontiers, picks targets and smooths paths.
"""

import math
from collections import deque

import numpy as np

import saranyu_layers as layers


def obstacle_mask(cost, block_cost=128, block_unknown=True):
    """Boolean mask for AStarPlanner.plan(): True = blocked.

    Blocks walls, the inscribed zone, fence-band cells with cost >= block_cost
    (128 ~ closer than 0.36 m to a wall, keeps clearance in 1 m corridors) and,
    if block_unknown, unmapped cells so the drone only flies through mapped space.
    """
    blocked = (cost >= block_cost) & (cost != layers.UNKNOWN)
    if block_unknown:
        blocked |= cost == layers.UNKNOWN
    return blocked


def frontier_cells(mp, bounds=None):
    """Known-free cells with at least one unknown 4-neighbour, inside bounds (metres)."""
    free, unknown = mp.free_mask, mp.unknown_mask
    nb = np.zeros_like(unknown)
    nb[1:, :] |= unknown[:-1, :]
    nb[:-1, :] |= unknown[1:, :]
    nb[:, 1:] |= unknown[:, :-1]
    nb[:, :-1] |= unknown[:, 1:]
    front = free & nb
    if bounds is not None:
        x0, y0, x1, y1 = bounds
        c0 = max(0, int(math.floor((x0 - mp.origin_x) / mp.resolution)))
        c1 = min(mp.width, int(math.ceil((x1 - mp.origin_x) / mp.resolution)))
        r0 = max(0, int(math.floor((y0 - mp.origin_y) / mp.resolution)))
        r1 = min(mp.height, int(math.ceil((y1 - mp.origin_y) / mp.resolution)))
        inside = np.zeros_like(front)
        inside[r0:r1, c0:c1] = True
        front &= inside
    return front


def cluster(front, min_size):
    """8-connected clusters of frontier cells: list of lists of (gx, gy), size >= min_size."""
    ys, xs = np.nonzero(front)
    todo = set(zip(xs.tolist(), ys.tolist()))
    out = []
    while todo:
        seed = todo.pop()
        group, q = [seed], deque([seed])
        while q:
            x, y = q.popleft()
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    n = (x + dx, y + dy)
                    if n in todo:
                        todo.remove(n)
                        group.append(n)
                        q.append(n)
        if len(group) >= min_size:
            out.append(group)
    return out


def nearest_free(blocked, cell, max_r):
    """Closest unblocked cell to `cell` within max_r cells (None if none)."""
    h, w = blocked.shape
    gx, gy = cell
    if 0 <= gx < w and 0 <= gy < h and not blocked[gy, gx]:
        return cell
    y0, y1 = max(0, gy - max_r), min(h, gy + max_r + 1)
    x0, x1 = max(0, gx - max_r), min(w, gx + max_r + 1)
    sub = ~blocked[y0:y1, x0:x1]
    if not sub.any():
        return None
    yy, xx = np.nonzero(sub)
    d = (xx + x0 - gx) ** 2 + (yy + y0 - gy) ** 2
    k = int(np.argmin(d))
    if d[k] > max_r * max_r:
        return None
    return (int(xx[k] + x0), int(yy[k] + y0))


def frontier_target(group, blocked, max_r):
    """Reachable cell for a frontier cluster: the unblocked member nearest the centroid,
    else the nearest unblocked cell around the centroid."""
    cx = sum(c[0] for c in group) / len(group)
    cy = sum(c[1] for c in group) / len(group)
    free_members = [c for c in group if not blocked[c[1], c[0]]]
    if free_members:
        return min(free_members, key=lambda c: (c[0] - cx) ** 2 + (c[1] - cy) ** 2)
    return nearest_free(blocked, (int(round(cx)), int(round(cy))), max_r)


def bresenham(x0, y0, x1, y1):
    dx, dy = abs(x1 - x0), -abs(y1 - y0)
    sx, sy = (1 if x0 < x1 else -1), (1 if y0 < y1 else -1)
    err = dx + dy
    while True:
        yield x0, y0
        if x0 == x1 and y0 == y1:
            return
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x0 += sx
        if e2 <= dx:
            err += dx
            y0 += sy


def shortcut(cells, blocked):
    """Line-of-sight shortcuts through unblocked cells (keeps the A* clearance margin)."""
    if len(cells) < 3:
        return list(cells)

    def clear(a, b):
        return all(not blocked[y, x] for x, y in bresenham(a[0], a[1], b[0], b[1]))

    out, i = [cells[0]], 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not clear(cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def densify(points, step):
    out = [points[0]]
    for a, b in zip(points, points[1:]):
        n = max(1, int(math.dist(a, b) / step))
        out += [(a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(1, n + 1)]
    return out


def path_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))
