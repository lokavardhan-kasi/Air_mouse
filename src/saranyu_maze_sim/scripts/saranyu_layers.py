"""
saranyu_layers: cost map and 1 m arena grid built on top of MapProcessor.

Plain Python + numpy (no ROS), shared by map_layers.py (visualisation) and
planner_harness.py (algorithm testing), so RViz shows exactly what the
algorithms receive.

Cost values follow the Nav2 convention:
  254  LETHAL     wall / obstacle cell
  253  INSCRIBED  drone centre here = propeller tips touch the obstacle (d <= robot_radius)
  252..1          virtual fence band: decays from 252 at robot_radius to 1 at
                  robot_radius + fence_distance
  0    FREE       further than the fence from any obstacle
  255  UNKNOWN    not mapped yet (and outside the fence of known obstacles)
"""

import math

import numpy as np

LETHAL = 254
INSCRIBED = 253
UNKNOWN = 255
FREE = 0

COLUMNS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'


def grid_box_name(i, j):
    """Arena grid box name: column letter (x index) + row number (y index + 1), e.g. H1."""
    return f'{COLUMNS[i]}{j + 1}'


def distance_field(occupied, resolution, max_dist):
    """Distance [m] from every cell to the nearest occupied cell, capped at max_dist + res.

    Centre-to-centre distance on the grid, computed with shifted copies of the
    occupancy mask (numpy only, no scipy/OpenCV needed).
    """
    h, w = occupied.shape
    cap = max_dist + resolution
    dist = np.full((h, w), cap, dtype=np.float32)
    dist[occupied] = 0.0
    r = int(math.ceil(max_dist / resolution))
    if r == 0 or not occupied.any():
        return dist
    pad = np.zeros((h + 2 * r, w + 2 * r), dtype=bool)
    pad[r:r + h, r:r + w] = occupied
    by_dist = {}
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            d = math.hypot(dx, dy) * resolution
            if 0 < d <= max_dist:
                by_dist.setdefault(round(d, 6), []).append((dx, dy))
    for d in sorted(by_dist, reverse=True):
        hit = np.zeros((h, w), dtype=bool)
        for dx, dy in by_dist[d]:
            hit |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
        dist[hit] = np.minimum(dist[hit], d)
    return dist


def build_costmap(mp, robot_radius=0.30, fence_distance=0.5):
    """Return (cost uint8[h, w], dist float32[h, w]) from a ready MapProcessor."""
    res = mp.resolution
    reach = robot_radius + fence_distance
    dist = distance_field(mp.occupied_mask, res, reach)
    cost = np.zeros(dist.shape, dtype=np.uint8)

    k = math.log(252.0) / max(fence_distance, 1e-6)
    band = (dist > robot_radius) & (dist <= reach)
    cost[band] = np.clip(np.round(252.0 * np.exp(-k * (dist[band] - robot_radius))), 1, 252)
    cost[dist <= robot_radius] = INSCRIBED
    cost[mp.occupied_mask] = LETHAL
    cost[mp.unknown_mask & (dist > reach)] = UNKNOWN
    return cost, dist


def cost_to_occupancy(cost):
    """Nav2 costmap -> OccupancyGrid values (0-100, -1), for RViz 'costmap' colour scheme."""
    out = np.empty(cost.shape, dtype=np.int8)
    mid = (cost >= 1) & (cost <= 252)
    out[cost == FREE] = 0
    out[mid] = (1 + (97 * (cost[mid].astype(np.int32) - 1)) // 251).astype(np.int8)
    out[cost == INSCRIBED] = 99
    out[cost == LETHAL] = 100
    out[cost == UNKNOWN] = -1
    return out


def arena_grid(mp, origin=(0.0, 0.0), cells=15, cell_size=1.0,
               edge_margin=0.15, min_occupied=3, min_known=0.5):
    """Classify each arena grid box: 100 occupied, 0 free, -1 unknown. Returns int8[cells, cells] (row=j).

    Only the interior of each box (edge_margin away from its edges) is examined, so
    the wall panels standing on the grid lines do not mark every box as occupied:
    'occupied' means something stands inside the box (survivor, debris, box).
    """
    res = mp.resolution
    out = np.full((cells, cells), -1, dtype=np.int8)
    for j in range(cells):
        for i in range(cells):
            x0 = origin[0] + i * cell_size + edge_margin
            y0 = origin[1] + j * cell_size + edge_margin
            x1 = origin[0] + (i + 1) * cell_size - edge_margin
            y1 = origin[1] + (j + 1) * cell_size - edge_margin
            c0 = int(math.floor((x0 - mp.origin_x) / res))
            r0 = int(math.floor((y0 - mp.origin_y) / res))
            c1 = int(math.ceil((x1 - mp.origin_x) / res))
            r1 = int(math.ceil((y1 - mp.origin_y) / res))
            c0, c1 = max(c0, 0), min(c1, mp.width)
            r0, r1 = max(r0, 0), min(r1, mp.height)
            if c1 <= c0 or r1 <= r0:
                continue
            occ = int(np.count_nonzero(mp.occupied_mask[r0:r1, c0:c1]))
            known = 1.0 - float(np.count_nonzero(mp.unknown_mask[r0:r1, c0:c1])) / ((r1 - r0) * (c1 - c0))
            if occ >= min_occupied:
                out[j, i] = 100
            elif known >= min_known:
                out[j, i] = 0
    return out
