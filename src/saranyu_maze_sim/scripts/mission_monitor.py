#!/usr/bin/env python3
"""
mission_monitor: live terminal view of how the explorer is planning.

Run it in a second terminal while the simulation is running:
    ros2 run saranyu_maze_sim mission_monitor.py
    ros2 run saranyu_maze_sim mission_monitor.py --ros-args -p color:=false   # plain text

It shows, refreshed twice a second:
  1. Frontier exploration: how many frontier clusters exist (edges of the mapped area),
     how many are reachable candidates, the nearest one and the goal that was chosen.
  2. Team A*: the last path the A* planned (to a frontier, an unmapped box or home):
     cells expanded into a path, its length, the smoothed waypoints actually flown,
     the clearance used and the planning time, or why it failed.
  3. Progress: goals reached, skipped, replans, stuck events, distance flown.
  4. The 15 x 15 arena (1 m boxes A1..O15, north up): mapped / object / unknown, with
     the drone (D), its current goal (T) and home (H).
  5. The last mission events.

Reads /saranyu/mission_status (JSON published by explorer.py). Changes nothing.
"""

import json
import sys

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

COLS = 'ABCDEFGHIJKLMNOPQRSTUVWXYZ'


class Monitor(Node):

    def __init__(self):
        super().__init__('mission_monitor')
        self.color = bool(self.declare_parameter('color', True).value) and sys.stdout.isatty()
        self.st = None
        self.create_subscription(String, '/saranyu/mission_status', self.on_status, 10)
        self.create_timer(0.5, self.draw)

    def c(self, text, code):
        return f'\033[{code}m{text}\033[0m' if self.color else text

    def on_status(self, msg):
        try:
            self.st = json.loads(msg.data)
        except ValueError:
            pass

    # --------------------------------------------------------------- drawing
    def box_of(self, xy, b):
        if xy is None:
            return None
        i = int((xy[0] - b[0]) // 1.0)
        j = int((xy[1] - b[1]) // 1.0)
        return i, j

    def draw(self):
        out = ['\033[2J\033[H'] if sys.stdout.isatty() else []
        st = self.st
        if st is None:
            out.append('Waiting for /saranyu/mission_status ... (is maze_sim.launch.py running?)')
            print('\n'.join(out), flush=True)
            return
        state_col = {'EXPLORE': '1;36', 'RETURN_HOME': '1;35', 'LANDING': '1;33',
                     'DONE': '1;32', 'ABORTED': '1;31', 'IDLE': '1;37'}.get(st['state'], '1')
        line = '-' * 78
        out.append(self.c('SARANYU MISSION MONITOR', '1') + '   state: ' + self.c(st['state'], state_col)
                   + f"   t = {st['t']:.1f} s   pose from: {st['pose_source']}")
        out.append(line)
        pose, home = st.get('pose'), st.get('home')
        fence = st.get('fence', '?')
        fcol = {'clear': '32', 'slowing': '33', 'stop': '31'}.get(fence, '0')
        ptxt = f'({pose[0]:6.2f}, {pose[1]:6.2f}) yaw {pose[2] * 57.2958:6.1f} deg' if pose else 'unknown'
        htxt = f'({home[0]:.2f}, {home[1]:.2f})' if home else '-'
        out.append(f'Drone {ptxt}   home {htxt}   fence: {self.c(fence, fcol)}'
                   f"   {'airborne' if st.get('airborne') else 'on ground'}")
        bx = st['boxes']
        pct = 100.0 * bx['mapped'] / max(bx['total'], 1)
        out.append(f"Map   {bx['mapped']}/{bx['total']} arena boxes mapped ({pct:.1f} %)   "
                   f"boxes with an object inside: {bx['occupied']}")
        al = st.get('algorithms') or {}
        if al:
            out.append(f"Algorithms from {al.get('folder', '?')}")
            out.append(f"   exploration: {al.get('explore', '?')}   path: {al.get('path', '?')}   map: {al.get('map', '?')}")
        out.append(line)

        fr = st.get('frontiers') or {}
        tg = st.get('target') or {}
        out.append(self.c('1) FRONTIER EXPLORATION', '1;36') + '  - decides WHERE to go next')
        out.append(f"   frontier clusters: {fr.get('clusters', '-')}   reachable candidates: "
                   f"{fr.get('candidates', '-')}   skipped (visited, still unknown): {fr.get('blacklisted', '-')}")
        nearest = fr.get('nearest_m')
        goal = tg.get('xy')
        kind = tg.get('kind') or '-'
        if tg.get('box'):
            kind += f" {tg['box']}"
        out.append(f"   nearest frontier: {('%.2f m' % nearest) if nearest is not None else '-'}   "
                   f"current goal: {('(%.2f, %.2f)' % tuple(goal)) if goal else '-'}  [{kind}]")

        a = st.get('astar') or {}
        out.append(self.c('2) PATH PLANNER (A*)', '1;35') + '  - decides HOW to get there (shortest safe path)')
        if not a:
            out.append('   no plan yet')
        elif a.get('ok'):
            out.append(f"   last plan -> {a.get('kind')}: {self.c('OK', '32')}   grid start {tuple(a['start'])} "
                       f"-> goal {tuple(a['goal'])}" + ('   (through unmapped space)' if a.get('unknown_ok') else ''))
            out.append(f"   A* path {a['cells']} cells = {a['raw_m']:.2f} m  ->  smoothed to {a['waypoints']} "
                       f"waypoints, {a['flown_m']:.2f} m flown   ({a['ms']:.1f} ms)")
            out.append(f"   clearance kept from walls: {a['clearance']}   path still to fly: {st.get('path_left_m', 0):.2f} m")
        else:
            out.append(f"   last plan -> {a.get('kind')}: {self.c('FAILED', '31')}  ({a.get('reason')})")
        s = st.get('stats') or {}
        out.append(self.c('3) PROGRESS', '1;33') + f"   goals reached {s.get('goals', 0)}   skipped {s.get('skipped', 0)}"
                   f"   replans {s.get('replans', 0)}   stuck {s.get('stuck', 0)}   A* calls {s.get('plans', 0)}"
                   f"   flown {s.get('distance', 0):.1f} m")
        out.append(line)

        # arena picture
        rows = st.get('grid_rows') or []
        b = st.get('bounds', [0, 0, 15, 15])
        n = len(rows)
        d_box = self.box_of(pose, b)
        t_box = self.box_of(goal, b)
        h_box = self.box_of(home, b)
        out.append('Arena (north up)   ' + self.c('D', '1;33') + ' drone  ' + self.c('T', '1;36')
                   + ' goal  ' + self.c('H', '1;32') + ' home   ' + self.c('.', '32') + ' mapped  '
                   + self.c('#', '31') + ' object in box  ' + self.c('?', '90') + ' unknown')
        out.append('      ' + ' '.join(COLS[i] for i in range(n)))
        for r, text in enumerate(rows):
            j = n - 1 - r
            cells = []
            for i, ch in enumerate(text):
                if d_box == (i, j):
                    cells.append(self.c('D', '1;33'))
                elif t_box == (i, j):
                    cells.append(self.c('T', '1;36'))
                elif h_box == (i, j):
                    cells.append(self.c('H', '1;32'))
                else:
                    cells.append(self.c(ch, {'.': '32', '#': '31', '?': '90'}[ch]))
            out.append(f'  {j + 1:>2}  ' + ' '.join(cells))
        # the strip just south of the arena (launch pad)
        pad = []
        for i in range(n):
            if d_box == (i, -1):
                pad.append(self.c('D', '1;33'))
            elif h_box == (i, -1):
                pad.append(self.c('H', '1;32'))
            else:
                pad.append(' ')
        out.append('  pad ' + ' '.join(pad) + '   <- launch area outside the entry')
        out.append(line)
        out.append(self.c('Recent events', '1'))
        for e in (st.get('events') or [])[-8:]:
            out.append('  ' + e)
        print('\n'.join(out), flush=True)


def main():
    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
