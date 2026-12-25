#!/usr/bin/env python3
"""
generate_arena.py: NIDAR AirMouse-style 15 x 15 m indoor arena for Gazebo Harmonic.

Follows the mission brief:
  * arena 15 x 15 m on a 1 m modular grid (cell = grid box, columns A-O, rows 1-15)
  * corridors 1 m wide (one grid cell), wall panels on the grid lines
  * 2 x 2 m rooms, one survivor (standing person) in each, up to 6
  * one entry/exit gap in the south wall, 2 ft x 2 ft launch area just outside it
  * 8 ft (2.44 m) walls and a covered top (collision-only ceiling)

The real layout is not disclosed before the mission, so the layout is generated
from a seed: same seed -> same arena, new seed -> new arena.

Outputs (in --out, default: current folder):
  <name>.sdf             Gazebo world (world name "saranyu_arena")
  <name>.pgm/.yaml       ground-truth occupancy map (map frame == world frame)
  <name>_truth.json      rooms, survivors (grid box), boxes, entry, spawn pose
  <name>_layout.png      top-down preview (only if Pillow is installed)

Usage:
  ros2 run saranyu_maze_sim generate_arena.py --seed 7 --out ~/saranyu_arenas
  ros2 launch saranyu_maze_sim maze_sim.launch.py world:=~/saranyu_arenas/arena_seed7.sdf
"""

import argparse
import json
import math
import os
import random
from collections import deque

N = 15                 # cells per side (1 m each)
WALL_T = 0.05          # wall panel thickness [m]
WALL_H = 2.44          # 8 ft
ENTRY_X = 7            # entry/exit through the south wall of cell (7, 0)
PAD = 0.61             # 2 ft launch area
PAD_Y = -0.75          # launch area centre, just outside the entry
RES = 0.05             # ground-truth map resolution
MAP_ORIGIN = (-1.0, -2.0)
MAP_SIZE = (17.0, 18.0)


def col_name(i):
    return 'ABCDEFGHIJKLMNO'[i]


def grid_box(i, j):
    return f'{col_name(i)}{j + 1}'


class Arena:
    """Walls on cell edges. h[i][j]: edge at y=j under cell (i,j). v[i][j]: edge at x=i."""

    def __init__(self, seed, rooms=6, braid=0.35):
        self.rng = random.Random(seed)
        self.seed = seed
        self.h = [[True] * (N + 1) for _ in range(N)]
        self.v = [[True] * N for _ in range(N + 1)]
        self.rooms = []
        self._carve_maze()
        self._place_rooms(rooms)
        self._braid(braid)
        self.h[ENTRY_X][0] = False
        assert self.connected(), 'arena not fully connected'

    # ---------------------------------------------------------------- topology
    def wall_between(self, a, b):
        (x0, y0), (x1, y1) = a, b
        if x0 == x1:
            return self.h[x0][max(y0, y1)]
        return self.v[max(x0, x1)][y0]

    def set_wall(self, a, b, value):
        (x0, y0), (x1, y1) = a, b
        if x0 == x1:
            self.h[x0][max(y0, y1)] = value
        else:
            self.v[max(x0, x1)][y0] = value

    @staticmethod
    def neighbours(c):
        x, y = c
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            if 0 <= x + dx < N and 0 <= y + dy < N:
                yield (x + dx, y + dy)

    def connected(self):
        seen = {(ENTRY_X, 0)}
        q = deque(seen)
        while q:
            c = q.popleft()
            for n in self.neighbours(c):
                if n not in seen and not self.wall_between(c, n):
                    seen.add(n)
                    q.append(n)
        return len(seen) == N * N

    def _carve_maze(self):
        start = (ENTRY_X, 0)
        seen = {start}
        stack = [start]
        while stack:
            c = stack[-1]
            options = [n for n in self.neighbours(c) if n not in seen]
            if not options:
                stack.pop()
                continue
            n = self.rng.choice(options)
            self.set_wall(c, n, False)
            seen.add(n)
            stack.append(n)

    def room_cells(self, room):
        x, y = room
        return [(x, y), (x + 1, y), (x, y + 1), (x + 1, y + 1)]

    def in_room(self, c):
        return any(c in self.room_cells(r) for r in self.rooms)

    def _place_rooms(self, count):
        candidates = [(x, y) for x in range(0, N - 1) for y in range(1, N - 1)]
        self.rng.shuffle(candidates)
        for cand in candidates:
            if len(self.rooms) >= count:
                break
            if abs(cand[0] - ENTRY_X) <= 2 and cand[1] <= 2:
                continue
            if all(max(abs(cand[0] - r[0]), abs(cand[1] - r[1])) >= 4 for r in self.rooms):
                self.rooms.append(cand)
        for room in self.rooms:
            cells = self.room_cells(room)
            for a in cells:
                for b in cells:
                    if a < b and abs(a[0] - b[0]) + abs(a[1] - b[1]) == 1:
                        self.set_wall(a, b, False)
            # keep 1-2 doors, close the rest if the arena stays connected
            doors = [(a, n) for a in cells for n in self.neighbours(a)
                     if n not in cells and not self.wall_between(a, n)]
            self.rng.shuffle(doors)
            keep = self.rng.choice([1, 2])
            for a, n in doors[keep:]:
                self.set_wall(a, n, True)
                if not self.connected_ignore_entry():
                    self.set_wall(a, n, False)

    def connected_ignore_entry(self):
        seen = {(ENTRY_X, 0)}
        q = deque(seen)
        while q:
            c = q.popleft()
            for n in self.neighbours(c):
                if n not in seen and not self.wall_between(c, n):
                    seen.add(n)
                    q.append(n)
        return len(seen) == N * N

    def _braid(self, p):
        for x in range(N):
            for y in range(N):
                c = (x, y)
                if self.in_room(c):
                    continue
                open_n = [n for n in self.neighbours(c) if not self.wall_between(c, n)]
                if len(open_n) == 1 and self.rng.random() < p:
                    closed = [n for n in self.neighbours(c)
                              if self.wall_between(c, n) and not self.in_room(n)]
                    if closed:
                        self.set_wall(c, self.rng.choice(closed), False)

    # ---------------------------------------------------------------- geometry
    def wall_segments(self):
        """Merge collinear wall edges. Returns (x0, y0, x1, y1) in metres."""
        segs = []
        for j in range(N + 1):
            i = 0
            while i < N:
                if self.h[i][j]:
                    k = i
                    while k < N and self.h[k][j]:
                        k += 1
                    segs.append((i, j, k, j))
                    i = k
                else:
                    i += 1
        for i in range(N + 1):
            j = 0
            while j < N:
                if self.v[i][j]:
                    k = j
                    while k < N and self.v[i][k]:
                        k += 1
                    segs.append((i, j, i, k))
                    j = k
                else:
                    j += 1
        return segs


# -------------------------------------------------------------------- SDF parts
def box_sdf(name, pose, size, rgb, collision=True, visual=True, static=True):
    x, y, z, yaw = pose
    sx, sy, sz = size
    r, g, b = rgb
    geo = f'<geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box></geometry>'
    col = f'<collision name="c">{geo}</collision>' if collision else ''
    vis = (f'<visual name="v">{geo}<material><ambient>{r} {g} {b} 1</ambient>'
           f'<diffuse>{r} {g} {b} 1</diffuse></material></visual>') if visual else ''
    return (f'    <model name="{name}"><static>{str(static).lower()}</static>'
            f'<pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{col}{vis}</link></model>\n')


def person_sdf(name, x, y, yaw, shirt):
    """Standing survivor (~1.7 m) from primitives: legs, torso, arms, head."""
    sr, sg, sb = shirt
    parts = [
        ('leg_l', 'cylinder', '<radius>0.07</radius><length>0.85</length>', (0, 0.1, 0.425), (0.15, 0.17, 0.3)),
        ('leg_r', 'cylinder', '<radius>0.07</radius><length>0.85</length>', (0, -0.1, 0.425), (0.15, 0.17, 0.3)),
        ('torso', 'box', '<size>0.24 0.42 0.62</size>', (0, 0, 1.16), (sr, sg, sb)),
        ('arm_l', 'cylinder', '<radius>0.05</radius><length>0.6</length>', (0, 0.27, 1.13), (sr, sg, sb)),
        ('arm_r', 'cylinder', '<radius>0.05</radius><length>0.6</length>', (0, -0.27, 1.13), (sr, sg, sb)),
        ('head', 'sphere', '<radius>0.115</radius>', (0, 0, 1.6), (0.87, 0.68, 0.53)),
    ]
    out = [f'    <model name="{name}"><static>true</static>'
           f'<pose>{x:.3f} {y:.3f} 0 0 0 {yaw:.3f}</pose><link name="link">']
    for pname, shape, dims, (px, py, pz), (r, g, b) in parts:
        geo = f'<geometry><{shape}>{dims}</{shape}></geometry>'
        out.append(f'<collision name="{pname}_c"><pose>{px} {py} {pz} 0 0 0</pose>{geo}</collision>'
                   f'<visual name="{pname}_v"><pose>{px} {py} {pz} 0 0 0</pose>{geo}'
                   f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>'
                   f'</material></visual>')
    out.append('</link></model>\n')
    return ''.join(out)


WORLD_HEAD = '''<?xml version="1.0" ?>
<!-- Generated by generate_arena.py (seed {seed}). NIDAR AirMouse-style 15 x 15 m arena.
     World frame == ROS map frame. Grid boxes: columns A-O along +x, rows 1-15 along +y.
     Entry/exit: south wall of box {entry}. Spawn (launch area): x={sx:.2f} y={sy:.2f} yaw={syaw:.4f} -->
<sdf version="1.9">
  <world name="saranyu_arena">
    <physics name="2ms" type="ignored">
      <max_step_size>0.002</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
    <gravity>0 0 -9.8066</gravity>
    <magnetic_field>6.0e-6 2.3e-5 -4.2e-5</magnetic_field>
    <atmosphere type="adiabatic"/>
    <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
    <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
    <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
    <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
    <scene>
      <ambient>0.7 0.7 0.7 1</ambient>
      <background>0.72 0.82 0.95 1</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>
    <light type="directional" name="sun">
      <cast_shadows>true</cast_shadows>
      <pose>7.5 7.5 20 0 0 0</pose>
      <diffuse>0.85 0.85 0.85 1</diffuse>
      <specular>0.2 0.2 0.2 1</specular>
      <direction>-0.3 0.2 -0.9</direction>
    </light>
    <model name="ground_plane"><static>true</static><link name="link">
      <collision name="c"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry></collision>
      <visual name="v"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        <material><ambient>0.55 0.55 0.52 1</ambient><diffuse>0.62 0.62 0.58 1</diffuse></material></visual>
    </link></model>
'''


def build(seed, out_dir, name):
    arena = Arena(seed)
    rng = random.Random(seed + 1000)
    parts = []
    sx, sy, syaw = ENTRY_X + 0.5, PAD_Y, math.pi / 2

    # floor grid lines (visual only) so grid boxes are visible in Gazebo
    for k in range(N + 1):
        parts.append(box_sdf(f'grid_x{k}', (k, N / 2, 0.002, 0), (0.02, N, 0.002),
                             (0.35, 0.35, 0.38), collision=False))
        parts.append(box_sdf(f'grid_y{k}', (N / 2, k, 0.002, 0), (N, 0.02, 0.002),
                             (0.35, 0.35, 0.38), collision=False))

    # wall panels
    for idx, (x0, y0, x1, y1) in enumerate(arena.wall_segments()):
        length = math.hypot(x1 - x0, y1 - y0) + WALL_T
        yaw = 0.0 if y0 == y1 else math.pi / 2
        parts.append(box_sdf(f'wall_{idx}', ((x0 + x1) / 2, (y0 + y1) / 2, WALL_H / 2, yaw),
                             (length, WALL_T, WALL_H), (0.78, 0.68, 0.52)))

    # covered top (net): collision only, so the view from above stays clear
    parts.append(box_sdf('ceiling_net', (N / 2, N / 2, WALL_H + 0.01, 0), (N, N, 0.02),
                         (1, 1, 1), visual=False))

    # launch area (2 ft x 2 ft) outside the entry
    parts.append(box_sdf('launch_area', (sx, sy, 0.003, 0), (PAD, PAD, 0.006),
                         (0.95, 0.45, 0.05), collision=False))

    # survivors (one per room) and boxes
    shirts = [(0.8, 0.1, 0.1), (0.1, 0.3, 0.8), (0.9, 0.7, 0.1),
              (0.1, 0.6, 0.2), (0.6, 0.1, 0.6), (0.9, 0.4, 0.1)]
    survivors, boxes = [], []
    for k, room in enumerate(arena.rooms):
        cells = arena.room_cells(room)
        # keep doorways clear: survivors/boxes only in room cells without a door,
        # pushed into the room's outer corner of that cell
        door_cells = {c for c in cells for n in arena.neighbours(c)
                      if n not in cells and not arena.wall_between(c, n)}
        inner = [c for c in cells if c not in door_cells]
        rng.shuffle(inner)
        rcx, rcy = room[0] + 1.0, room[1] + 1.0

        def corner(c, off):
            ccx, ccy = c[0] + 0.5, c[1] + 0.5
            return (ccx + off * (1 if ccx > rcx else -1), ccy + off * (1 if ccy > rcy else -1))

        sc = inner[0] if inner else cells[0]
        bc = inner[1] if len(inner) > 1 else None
        px, py = corner(sc, 0.22)
        parts.append(person_sdf(f'survivor_{k + 1}', px, py, rng.uniform(-math.pi, math.pi),
                                shirts[k % len(shirts)]))
        survivors.append({'id': k + 1, 'x': round(px, 3), 'y': round(py, 3),
                          'grid_box': grid_box(*sc), 'cell': list(sc)})
        if bc is None:
            continue
        bw, bh = rng.uniform(0.35, 0.5), rng.choice([0.4, 0.6, 1.2])
        bx, by = corner(bc, 0.5 - bw / 2 - 0.06)
        parts.append(box_sdf(f'box_{k + 1}', (bx, by, bh / 2, rng.uniform(0, 1.5)),
                             (bw, bw, bh), (0.55, 0.4, 0.25)))
        boxes.append({'x': bx, 'y': by, 'size': round(bw, 2), 'height': bh,
                      'grid_box': grid_box(*bc)})

    os.makedirs(out_dir, exist_ok=True)
    sdf = (WORLD_HEAD.format(seed=seed, entry=grid_box(ENTRY_X, 0), sx=sx, sy=sy, syaw=syaw)
           + ''.join(parts) + '  </world>\n</sdf>\n')
    with open(os.path.join(out_dir, f'{name}.sdf'), 'w') as f:
        f.write(sdf)

    # ---------------- ground-truth map (walls + objects tall enough for the LiDAR)
    w, hgt = int(round(MAP_SIZE[0] / RES)), int(round(MAP_SIZE[1] / RES))
    grid = [[254] * w for _ in range(hgt)]   # PGM: 254 free, 0 occupied

    def fill(xa, ya, xb, yb):
        i0 = max(0, int(math.floor((xa - MAP_ORIGIN[0]) / RES)))
        i1 = min(w, int(math.ceil((xb - MAP_ORIGIN[0]) / RES)))
        j0 = max(0, int(math.floor((ya - MAP_ORIGIN[1]) / RES)))
        j1 = min(hgt, int(math.ceil((yb - MAP_ORIGIN[1]) / RES)))
        for j in range(j0, j1):
            row = grid[hgt - 1 - j]
            for i in range(i0, i1):
                row[i] = 0

    t = WALL_T / 2
    for x0, y0, x1, y1 in arena.wall_segments():
        fill(min(x0, x1) - t, min(y0, y1) - t, max(x0, x1) + t, max(y0, y1) + t)
    for s in survivors:
        fill(s['x'] - 0.2, s['y'] - 0.2, s['x'] + 0.2, s['y'] + 0.2)
    for b in boxes:
        if b['height'] >= 1.2:
            half = b['size'] * 0.75
            fill(b['x'] - half, b['y'] - half, b['x'] + half, b['y'] + half)

    with open(os.path.join(out_dir, f'{name}.pgm'), 'wb') as f:
        f.write(f'P5\n{w} {hgt}\n255\n'.encode())
        f.write(bytes(v for row in grid for v in row))
    with open(os.path.join(out_dir, f'{name}.yaml'), 'w') as f:
        f.write(f'# Ground truth for {name} (seed {seed}); map frame == world frame\n'
                f'image: {name}.pgm\nmode: trinary\nresolution: {RES}\n'
                f'origin: [{MAP_ORIGIN[0]}, {MAP_ORIGIN[1]}, 0.0]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')

    truth = {
        'seed': seed, 'world_name': 'saranyu_arena', 'arena_size_m': [N, N],
        'grid': 'columns A-O along +x (x 0-15 m), rows 1-15 along +y (y 0-15 m)',
        'entry_exit_grid_box': grid_box(ENTRY_X, 0),
        'spawn': {'x': sx, 'y': sy, 'yaw': round(syaw, 4)},
        'rooms': [{'grid_boxes': [grid_box(*c) for c in arena.room_cells(r)]} for r in arena.rooms],
        'survivors': survivors, 'boxes': boxes,
    }
    with open(os.path.join(out_dir, f'{name}_truth.json'), 'w') as f:
        json.dump(truth, f, indent=1)

    try:
        render_preview(arena, survivors, boxes, os.path.join(out_dir, f'{name}_layout.png'))
    except ImportError:
        pass
    return truth


def render_preview(arena, survivors, boxes, path):
    from PIL import Image, ImageDraw
    s, m = 40, 50
    img = Image.new('RGB', (N * s + 2 * m, N * s + 2 * m + 40), (250, 250, 250))
    d = ImageDraw.Draw(img)
    X = lambda x: m + x * s                      # noqa: E731
    Y = lambda y: m + (N - y) * s                # noqa: E731
    for k in range(N + 1):
        d.line([X(k), Y(0), X(k), Y(N)], fill=(225, 225, 230))
        d.line([X(0), Y(k), X(N), Y(k)], fill=(225, 225, 230))
    for r in arena.rooms:
        d.rectangle([X(r[0]), Y(r[1] + 2), X(r[0] + 2), Y(r[1])], fill=(255, 243, 205))
    for x0, y0, x1, y1 in arena.wall_segments():
        d.line([X(x0), Y(y0), X(x1), Y(y1)], fill=(60, 45, 30), width=4)
    for b in boxes:
        h = b['size'] / 2 * s
        d.rectangle([X(b['x']) - h, Y(b['y']) - h, X(b['x']) + h, Y(b['y']) + h], fill=(150, 110, 70))
    for sv in survivors:
        d.ellipse([X(sv['x']) - 8, Y(sv['y']) - 8, X(sv['x']) + 8, Y(sv['y']) + 8], fill=(220, 30, 30))
        d.text((X(sv['x']) + 9, Y(sv['y']) - 6), f"S{sv['id']}", fill=(160, 0, 0))
    for i in range(N):
        d.text((X(i + 0.4), Y(0) + 6), col_name(i), fill=(0, 0, 0))
        d.text((X(0) - 22, Y(i + 0.65)), str(i + 1), fill=(0, 0, 0))
    px, py = ENTRY_X + 0.5, PAD_Y
    h = PAD / 2 * s
    d.rectangle([X(px) - h, Y(py) - h, X(px) + h, Y(py) + h], fill=(245, 120, 20))
    d.text((X(px) + h + 4, Y(py) - 6), 'launch / entry-exit', fill=(180, 80, 0))
    d.text((m, N * s + 2 * m + 12), f'seed {arena.seed}: walls brown, rooms yellow, '
           'survivors red, boxes tan', fill=(60, 60, 60))
    img.save(path)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawTextHelpFormatter)
    ap.add_argument('--seed', type=int, default=7)
    ap.add_argument('--out', default='.')
    ap.add_argument('--name', default=None, help='file name stem (default arena_seed<seed>)')
    a, _ = ap.parse_known_args()
    name = a.name or f'arena_seed{a.seed}'
    out = os.path.abspath(os.path.expanduser(a.out))
    truth = build(a.seed, out, name)
    print(f'Wrote {name}.sdf/.pgm/.yaml/_truth.json to {out}')
    print('Survivors:', ', '.join(f"S{s['id']}={s['grid_box']}" for s in truth['survivors']))
    print(f"Launch: ros2 launch saranyu_maze_sim maze_sim.launch.py world:={os.path.join(out, name + '.sdf')}")


if __name__ == '__main__':
    main()
