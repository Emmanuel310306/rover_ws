"""
dig_plan: where the automatic dig + dump loop (mission:=dig) digs, and the way to the berm.
Settings: config/dig_mission.yaml (arena metres). Used by mission.py.

The dig points are where the ROVER CENTRE stops; the bucket digs bucket_reach in front of it.
Order ("next to the last one"): the first row goes DOWN from top_y in steps of `spacing`; the
next row is row_step closer to the middle of the arena and goes back UP, and so on (snake).
So every new point is right next to the one before, and none is used twice until all are done.

    python3 -m rover_navigation.dig_plan        # print the points of the current settings
"""
import math
import os
import sys

import yaml

ARENA = (9.0, 5.0)    # m, inner size: x towards the Excavation zone, y towards the Starting zone
PROGRESS = os.path.expanduser('~/.ros/dig_progress.yaml')   # last dig point of the last run


def default_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('rover_navigation'), 'config',
                            'dig_mission.yaml')
    except Exception:                                    # noqa: BLE001 - not installed: source tree
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'dig_mission.yaml')


def load(path=''):
    with open(path or default_file()) as f:
        return yaml.safe_load(f)


def spots(cfg, clearance=0.9):
    """[(x, y), ...] rover-centre positions in digging order (arena metres)."""
    d, reach = cfg['dig'], float(cfg['bucket_reach'])
    step, row_step = float(d['spacing']), float(d['row_step'])
    if step < 0.1 or row_step < 0.1:
        raise ValueError('dig spacing / row_step must be at least 0.1 m')
    top = min(float(d['top_y']), ARENA[1] - clearance)
    bottom = max(float(d['bottom_y']), clearance)
    ys, y = [], top
    while y >= bottom - 1e-6:
        ys.append(round(y, 3))
        y -= step
    zone_min = float(cfg['excavation_zone_x'][0]) + float(cfg['zone_margin'])
    zone_max = float(cfg['excavation_zone_x'][1]) - float(cfg['zone_margin'])
    xs, x = [], min(float(d['first_row_x']), ARENA[0] - clearance)
    while x + reach >= zone_min - 1e-6:
        if x + reach <= zone_max + 1e-6:
            xs.append(round(x, 3))
        x -= row_step
    out = []
    for r, x in enumerate(xs):
        out += [(x, y) for y in (ys if r % 2 == 0 else ys[::-1])]
    if not out:
        raise ValueError('no dig point fits: check dig: / excavation_zone_x in dig_mission.yaml')
    return out


def route(cfg):
    """P4, the berm, the rover-centre position for dumping, and the heading there (arena metres,
    rad): the rover turns at P4 to face the berm, drives straight in, and the bucket is over it."""
    px, py = (float(v) for v in cfg['via_point'])
    bx, by = (float(v) for v in cfg['berm'])
    head = math.atan2(by - py, bx - px)
    reach = float(cfg['bucket_reach'])
    dump = (bx - reach * math.cos(head), by - reach * math.sin(head))
    if math.hypot(dump[0] - px, dump[1] - py) < 0.2 or \
            (dump[0] - px) * math.cos(head) + (dump[1] - py) * math.sin(head) <= 0:
        raise ValueError('via_point is too close to the berm (it must be more than bucket_reach + '
                         '0.2 m away)')
    return (px, py), (bx, by), dump, head


def drop_spots(cfg):
    """Where the BUCKET drops the loads on the berm, in turn: [{'x', 'y' (arena m), 'off' (m
    sideways, + = left as the rover drives in), 'turn' (rad from driving straight at the centre),
    'moved' (True = the offset was too big and moved in)}]. Every spot keeps the whole bucket inside
    the berm area, and the rover (stopping bucket_reach before it) at least 0.5 m off the walls."""
    (px, py), (bx, by), _, head = route(cfg)
    bw, bh = (float(v) for v in cfg.get('berm_size', [1.25, 0.9]))
    half = float(cfg.get('bucket_width', 0.30)) / 2
    reach = float(cfg['bucket_reach'])
    sx, sy = -math.sin(head), math.cos(head)             # sideways: to the LEFT when driving in
    room = abs(sx) * bw / 2 + abs(sy) * bh / 2 - half    # how far sideways the bucket can go
    if room < 0:
        raise ValueError('the bucket is wider than the berm area (berm_size / bucket_width)')
    out = []
    for o in cfg.get('dump_offsets', [0.0]) or [0.0]:
        off = min(max(float(o), -room), room)
        x, y = bx + off * sx, by + off * sy
        d = math.hypot(x - px, y - py)
        rx, ry = x - reach * (x - px) / d, y - reach * (y - py) / d      # where the rover stops
        if min(rx, ry, ARENA[0] - rx, ARENA[1] - ry) < 0.5:
            raise ValueError(f'dump offset {o}: the rover would stop at ({rx:.2f}, {ry:.2f}), '
                             'closer than 0.5 m to an arena wall')
        out.append({'x': x, 'y': y, 'off': off, 'moved': abs(off - float(o)) > 1e-6,
                    'turn': wrap(math.atan2(y - py, x - px) - head)})
    return out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def main():
    cfg = load(sys.argv[1] if len(sys.argv) > 1 else '')
    pts = spots(cfg)
    via, berm, dump, head = route(cfg)
    reach = float(cfg['bucket_reach'])
    print(f'{len(pts)} dig points (rover centre; the bucket digs {reach:.2f} m further in x):')
    for i, (x, y) in enumerate(pts, 1):
        print(f'  {i:2d}: ({x:.2f}, {y:.2f})')
    print(f'P4 {via}, berm {berm}: the rover stops at ({dump[0]:.2f}, {dump[1]:.2f}) '
          f'facing {math.degrees(head):.0f} deg')
    print('drop spots on the berm (one per load, in turn):')
    for i, d in enumerate(drop_spots(cfg), 1):
        side = 'centre' if abs(d['off']) < 0.005 else \
            f"{abs(d['off']):.2f} m {'left' if d['off'] > 0 else 'right'}"
        print(f"  {i}: bucket at ({d['x']:.2f}, {d['y']:.2f})  {side:13s} turn "
              f"{math.degrees(d['turn']):+.0f} deg"
              + ('  (moved in: berm edge)' if d['moved'] else ''))


if __name__ == '__main__':
    main()
