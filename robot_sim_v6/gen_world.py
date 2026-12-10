#!/usr/bin/env python3
"""Generate worlds/arena.sdf (Gazebo Sim). Jalankan: python3 gen_world.py [output.sdf]"""
import math
import os
import sys

try:
    from . import course as c
except ImportError:
    import course as c

COLORS = {'green': (0.1, 0.85, 0.1), 'red': (0.9, 0.1, 0.1), 'blue': (0.1, 0.3, 0.9),
          'wall': (0.65, 0.45, 0.25), 'stone': (0.62, 0.62, 0.65), 'floor': (0.93, 0.93, 0.93),
          'pad': (0.55, 0.38, 0.2), 'gold': (0.85, 0.68, 0.15), 'tileA': (0.93, 0.90, 0.82), 'grass': (0.34, 0.34, 0.36), 'sand': (0.82, 0.72, 0.50), 'asphalt': (0.17, 0.17, 0.19), 'white': (0.95, 0.95, 0.95), 'tileB': (0.40, 0.40, 0.48),
          'darkstone': (0.22, 0.20, 0.22), 'wood': (0.50, 0.34, 0.18), 'thatch': (0.78, 0.62, 0.25), 'darkwood': (0.30, 0.20, 0.10), 'bgreen': (0.2, 0.7, 0.3)}


def mat(col):
    r, g, b = COLORS[col]
    return f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>"


def box(sx, sy, sz):
    return f"<box><size>{sx} {sy} {sz}</size></box>"


def cyl(r, h):
    return f"<cylinder><radius>{r}</radius><length>{h}</length></cylinder>"


def sph(r):
    return f"<sphere><radius>{r}</radius></sphere>"


def vis(name, geom, col, pose="0 0 0 0 0 0"):
    return f'<visual name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry>{mat(col)}</visual>'


def col(name, geom, pose="0 0 0 0 0 0"):
    return f'<collision name="{name}"><pose>{pose}</pose><geometry>{geom}</geometry></collision>'


def model(name, x, y, z, body, yaw=0.0):
    return (f'<model name="{name}"><static>true</static><pose>{x:.3f} {y:.3f} {z:.3f} 0 0 {yaw:.4f}</pose>'
            f'<link name="link">{body}</link></model>\n')


def build():
    o = []
    # ---- lantai: pasir di luar arena, rumput di dalam, jalan aspal mengikuti rute mobil ----
    o.append(model('ground', 0, 0, 0, vis('v', box(120, 80, 0.01), 'sand') + col('c', box(120, 80, 0.1), '0 0 -0.05 0 0 0')))
    # Area hijau lama diganti alas kerikil abu-abu agar tidak memicu deteksi warna hijau.
    o.append(model('grass', 0, 0, 0, vis('v', box(60.3, 30.3, 0.02), 'grass')))

    # Kerikil kecil dekoratif. Hanya visual (tanpa collision) dan tidak diletakkan di koridor jalan.
    def point_seg_dist(px, py, a, b):
        dx, dy = b[0] - a[0], b[1] - a[1]
        den = dx * dx + dy * dy
        t = 0.0 if den < 1e-9 else max(0.0, min(1.0, ((px-a[0])*dx + (py-a[1])*dy) / den))
        return math.hypot(px - (a[0] + t*dx), py - (a[1] + t*dy))

    road_segments = []
    for side in ('left', 'right'):
        pts = c.road_points(side)
        road_segments.extend(zip(pts[:-1], pts[1:]))
    pebble_body = ''
    pebble_colors = [(0.48, 0.48, 0.50), (0.25, 0.25, 0.27), (0.58, 0.57, 0.55), (0.40, 0.39, 0.38)]
    idx = 0
    for gy in range(-11, 12):
        for gx in range(-22, 23):
            px = gx * 1.35 + 0.28 * math.sin(gx * 2.13 + gy * 0.71)
            py = gy * 1.35 + 0.24 * math.cos(gx * 0.63 - gy * 1.91)
            if any(point_seg_dist(px, py, a, b) < c.ROAD_W / 2 + 0.42 for a, b in road_segments):
                continue
            sx = 0.10 + 0.07 * (0.5 + 0.5 * math.sin(idx * 1.71))
            sy = 0.06 + 0.06 * (0.5 + 0.5 * math.cos(idx * 1.27))
            sz = 0.018
            rgb = pebble_colors[idx % len(pebble_colors)]
            color_name = f'pebble{idx % len(pebble_colors)}'
            COLORS[color_name] = rgb
            pebble_body += vis(f'p{idx}', box(sx, sy, sz), color_name,
                               f'{px:.3f} {py:.3f} 0.020 {0.04*math.sin(idx):.3f} {0.04*math.cos(idx):.3f} {((idx*37)%180)*math.pi/180:.4f}')
            idx += 1
    o.append(model('gravel_pebbles', 0, 0, 0, pebble_body))

    for side in ('left', 'right'):
        pts = c.road_points(side)
        rd = ''.join(vis(f'a{k}', cyl(c.ROAD_W / 2, 0.024), 'asphalt', f'{x:.3f} {y:.3f} 0 0 0 0') for k, (x, y) in enumerate(pts))
        o.append(model(f'road_{side}', 0, 0, 0, rd))
        # marka putus-putus putih di tengah jalan (mengikuti rute)
        mk, acc, k = '', 0.0, 0
        for (x0, y0), (x1, y1) in zip(pts[:-1], pts[1:]):
            d = math.dist((x0, y0), (x1, y1))
            acc += d
            if acc >= 1.2:
                acc = 0.0
                yaw = math.atan2(y1 - y0, x1 - x0)
                mk += vis(f'm{k}', box(0.5, 0.1, 0.03), 'white', f'{x1:.3f} {y1:.3f} 0 0 0 {yaw:.4f}')
                k += 1
        o.append(model(f'lane_{side}', 0, 0, 0, mk))

    for i, (cx, cy, sx, sy) in enumerate(c.WALLS):
        g = box(sx, sy, c.WALL_H)
        o.append(model(f'wall_{i}', cx, cy, c.WALL_H / 2, vis('v', g, 'wall') + col('c', g)))

    # ---- castle: menara sudut + gerigi (merlon) ----
    for i, (cx, cy, r, h) in enumerate(c.TOWERS):
        body = vis('v', cyl(r, h), 'stone', f'0 0 0 0 0 0') + col('c', cyl(r, h))
        for k in range(8):
            a = k * math.pi / 4
            px, py = (r - 0.25) * math.cos(a), (r - 0.25) * math.sin(a)
            body += vis(f'm{k}', box(0.6 * r / 1.6 + 0.15, 0.5, 0.6), 'stone',
                        f'{px:.3f} {py:.3f} {h / 2 + 0.3:.3f} 0 0 {a:.4f}')
        body += vis('door', box(0.1, 0.7, 1.2), 'wall', f'{r - 0.02:.3f} 0 {-h / 2 + 0.6:.3f} 0 0 0') if r > 1.5 else ''
        o.append(model(f'tower_{i}', cx, cy, h / 2, body))

    bl, k = '', 0
    for wi, (cx, cy, sx, sy) in enumerate(c.WALLS):
        if wi == 4:          # sekat tengah: tanpa gerigi
            continue
        horiz = sx > sy
        length = sx if horiz else sy
        n = int(length // 2.0)
        for j in range(n):
            s = -length / 2 + 1.0 + 2.0 * j
            x, y = (cx + s, cy) if horiz else (cx, cy + s)
            g = box(1.0, c.WALL_T, 0.5) if horiz else box(c.WALL_T, 1.0, 0.5)
            bl += vis(f'g{k}', g, 'wall', f'{x:.2f} {y:.2f} {c.WALL_H + 0.25:.2f} 0 0 0')
            k += 1
    o.append(model('battlements', 0, 0, 0, bl))

    # ---- patung ksatria di tengah map ----
    sx0, sy0 = c.STATUE
    st = vis('p1', box(1.8, 1.8, 0.8), 'stone', '0 0 0.4 0 0 0') + col('c1', box(1.8, 1.8, 0.8), '0 0 0.4 0 0 0')
    st += vis('p2', box(1.3, 1.3, 0.2), 'stone', '0 0 0.9 0 0 0')
    st += vis('legL', cyl(0.15, 0.9), 'gold', '-0.18 0 1.45 0 0 0') + vis('legR', cyl(0.15, 0.9), 'gold', '0.18 0 1.45 0 0 0')
    st += vis('torso', box(0.6, 0.35, 0.8), 'gold', '0 0 2.3 0 0 0')
    st += vis('head', sph(0.22), 'gold', '0 0 2.95 0 0 0')
    st += vis('armL', cyl(0.09, 0.7), 'gold', '-0.42 0 2.3 0 0 0') + vis('armR', cyl(0.09, 0.7), 'gold', '0.42 0 3.0 0 0 0')
    st += vis('hilt', box(0.4, 0.06, 0.06), 'stone', '0.42 0 3.35 0 0 0') + vis('blade', cyl(0.035, 1.0), 'stone', '0.42 0 3.9 0 0 0')
    st += col('c2', cyl(0.4, 2.4), '0 0 2.2 0 0 0')
    o.append(model('statue', sx0, sy0, 0, st))

    # ---- bola, objek, pad: kedua sisi simetris ----
    for side in ('left', 'right'):
        for i, (x, y, cname) in enumerate(c.balls(side)):
            g = sph(c.BALL_R)
            o.append(model(f'ball_{side}_{i}_{cname}', x, y, c.BALL_R, vis('v', g, cname) + col('c', g)))
        for j, (u, v) in enumerate(c.BLUE_BALLS):
            x, y = c.world_xy(u, v, side)
            g = sph(c.BLUE_BALL_R)
            o.append(model(f'start_ball_{side}_{j}', x, y, c.BLUE_BALL_R, vis('v', g, 'blue') + col('c', g)))
        for nm, (u, v), cn in (('blue_box', c.BLUE_BOX, 'blue'), ('green_box', c.GREEN_BOX, 'bgreen')):
            x, y = c.world_xy(u, v, side)
            g = box(*c.BOX_SIZE)
            o.append(model(f'{nm}_{side}', x, y, c.BOX_SIZE[2] / 2, vis('v', g, cn) + col('c', g)))
        x, y = c.world_xy(c.PAD[0], c.PAD[1], side)
        hb = vis('plank', box(c.PAD[2], c.PAD[3], 0.02), 'wood', f'{x:.3f} {y:.3f} 0.015 0 0 0')
        for k, (wx, wy, su, sv) in enumerate(c.hut_walls(side)):
            hb += vis(f'w{k}', box(su, sv, c.HUT_H), 'wood', f'{wx:.3f} {wy:.3f} {c.HUT_H / 2:.3f} 0 0 0')
            hb += col(f'wc{k}', box(su, sv, c.HUT_H), f'{wx:.3f} {wy:.3f} {c.HUT_H / 2:.3f} 0 0 0')
        rx, ry = c.world_xy(c.HUT_ROOF[0], c.HUT_ROOF[1], side)
        panel = box(1.253, c.HUT_ROOF[2], 0.06)
        hb += vis('roofL', panel, 'thatch', f'{rx - 0.55:.3f} {ry:.3f} 1.35 0 -0.5 0')
        hb += vis('roofR', panel, 'thatch', f'{rx + 0.55:.3f} {ry:.3f} 1.35 0 0.5 0')
        hb += vis('ridge', box(0.12, c.HUT_ROOF[2], 0.08), 'darkwood', f'{rx:.3f} {ry:.3f} 1.65 0 0 0')
        for k, (pu, pv) in enumerate([(24.95, 3.3), (26.45, 3.3)]):
            px, py = c.world_xy(pu, pv, side)
            hb += vis(f'post{k}', cyl(0.06, 1.05), 'darkwood', f'{px:.3f} {py:.3f} 0.525 0 0 0')
        o.append(model(f'hut_{side}', 0, 0, 0, hb))

    head = '''<?xml version="1.0"?>
<sdf version="1.9">
<world name="castle_arena">
<physics name="default" type="ode"><max_step_size>0.004</max_step_size><real_time_factor>1.0</real_time_factor></physics>
<plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
<plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
<plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
<plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors"><render_engine>ogre2</render_engine></plugin>
<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>
<scene><ambient>0.5 0.5 0.5 1</ambient><background>0.8 0.85 0.9 1</background><shadows>true</shadows><grid>false</grid><origin_visual>false</origin_visual></scene>
<light type="directional" name="sun"><cast_shadows>true</cast_shadows><pose>0 0 20 0 0 0</pose>
<diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -1</direction></light>
'''
    return head + ''.join(o) + '</world>\n</sdf>\n'


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
        os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'worlds', 'arena.sdf')
    with open(out, 'w') as f:
        f.write(build())
    print('tulis', out)


if __name__ == '__main__':
    main()
