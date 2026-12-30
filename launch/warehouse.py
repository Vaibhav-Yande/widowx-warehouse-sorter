"""Builds the warehouse around the sorting line (used by sim_3_widowx.launch.py).

Everything is one static model called "warehouse". It throws no shadows and adds no lights, so the
cameras see the belt exactly as they do without it.

The sizes below follow published safety figures. This is a visual model, not a certified design.
"""
import os
import xml.etree.ElementTree as ET
from math import pi

# --- robot cell guarding ---
FENCE_X, FENCE_Y = (-2.4, 2.4), (-1.6, 1.9)
FENCE_H = 2.0           # ISO 10218-2:2011: perimeter guard at least 1.4 m high
FENCE_GAP = 0.15        # under the panels; too low to crawl through
GATE = (1.1, 2.1)       # x range of the interlocked gate in the south fence
# The belt enters through a tunnel. An opening of up to 120 mm needs 850 mm to the danger zone
# (ISO 13857); the arms reach x = -1.55 at full stretch.
TUNNEL_X = (-2.4, -1.55)
TUNNEL_TOP = 0.265      # the belt surface is at 0.16, so the opening is 105 mm high
# --- people ---
WALK = 1.2              # walkway width; OSHA 1910.36(g): at least 0.71 m (28 in)
LINE = 0.10             # floor line width
DOOR_W, DOOR_H = 1.1, 2.1       # OSHA 1910.36(g): at least 0.71 m wide, 2.03 m under projections
RAIL_H = 1.07           # guardrail, OSHA 1910.29(b): 42 in
ESTOP_Z = 1.1           # emergency stop button height
EXTINGUISHER_Z = 1.2    # carrying handle; OSHA guidance: 3.5 to 5 ft
PANEL_CLEAR = 0.92      # free floor in front of the electrical panel, OSHA 1910.303(g): 3 ft
# --- building ---
Y0, Y1, X1 = -5.0, 6.0, 6.0
WALL_H = 3.5

GREY, DARK, WHITE = (.62, .64, .66), (.2, .2, .22), (.93, .93, .93)
YELLOW, RED, GREEN = (.98, .78, .05), (.8, .05, .05), (.0, .5, .25)
AMBER, ORANGE, BLUE = (1., .6, .0), (.9, .35, .05), (.1, .2, .45)
WOOD, CARTON = (.6, .45, .28), (.72, .55, .36)


class Warehouse:
    def __init__(self, media):
        self.media = media
        self.model = ET.fromstring(
            '<model name="warehouse"><static>true</static><link name="link"/></model>')
        self.link = self.model.find('link')
        self.n = 0

    def add(self, geometry, pose, look, solid=False, transparency=0.0):
        self.n += 1
        pose = '<pose>' + ' '.join(f'{v:.4f}' for v in pose) + '</pose>'
        self.link.append(ET.fromstring(
            f'<visual name="v{self.n}">{pose}<cast_shadows>false</cast_shadows>'
            f'<transparency>{transparency}</transparency><geometry>{geometry}</geometry>'
            f'<material>{look}</material></visual>'))
        if solid:
            self.link.append(ET.fromstring(
                f'<collision name="c{self.n}">{pose}<geometry>{geometry}</geometry></collision>'))

    @staticmethod
    def paint(rgb):
        c = ' '.join(str(v) for v in rgb)
        return f'<ambient>{c} 1</ambient><diffuse>{c} 1</diffuse>'

    def box(self, x, y, z, rgb, solid=False, transparency=0.0):
        """Box from (min, max) ranges."""
        size = ' '.join(f'{b - a:.4f}' for a, b in (x, y, z))
        self.add(f'<box><size>{size}</size></box>',
                 (sum(x) / 2, sum(y) / 2, sum(z) / 2, 0, 0, 0), self.paint(rgb), solid, transparency)

    def cyl(self, x, y, z, r, rgb, tilt=(0, 0, 0)):
        self.add(f'<cylinder><radius>{r}</radius><length>{z[1] - z[0]:.4f}</length></cylinder>',
                 (x, y, sum(z) / 2, *tilt), self.paint(rgb))

    def sign(self, name, x, y, z, w, h, facing):
        """Picture signs/<name>.png, readable by someone standing on the `facing` side of it."""
        yaw = {'+x': 0, '+y': pi / 2, '-x': pi, '-y': -pi / 2}
        rot = (0, -pi / 2, 0) if facing == 'floor' else (0, 0, yaw[facing])
        self.add(f'<mesh><uri>file://{self.media}/quad.obj</uri><scale>1 {w} {h}</scale></mesh>',
                 (x, y, z, *rot),
                 '<ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><pbr><metal>'
                 f'<albedo_map>file://{self.media}/{name}.png</albedo_map>'
                 '<metalness>0</metalness><roughness>1</roughness></metal></pbr>')

    # ---- parts ----
    def outline(self, x, y, rgb=YELLOW):
        """Painted floor rectangle, lines inside the given range."""
        z = (0.001, 0.004)
        for a in (y[0], y[1] - LINE):
            self.box(x, (a, a + LINE), z, rgb)
        for a in (x[0], x[1] - LINE):
            self.box((a, a + LINE), (y[0] + LINE, y[1] - LINE), z, rgb)

    def panel(self, axis, at, span, z=(FENCE_GAP, FENCE_H), rgb=YELLOW):
        """Clear guard panel in a coloured frame along `axis`, standing at `at` on the other axis."""
        def put(s, zz, t, colour, **kw):
            a = (at - t / 2, at + t / 2)
            self.box(*((s, a) if axis == 'x' else (a, s)), zz, colour, **kw)
        put(span, z, 0.008, (.8, .9, .95), solid=True, transparency=0.85)
        put(span, (z[1] - 0.04, z[1]), 0.03, rgb)
        put(span, (z[0], z[0] + 0.04), 0.03, rgb)

    def estop(self, x, y, facing):
        d = {'+y': (0, 1), '-y': (0, -1), '-x': (-1, 0), '+x': (1, 0)}[facing]
        self.box((x - .05, x + .05), (y - .05, y + .05), (ESTOP_Z - .06, ESTOP_Z + .06), YELLOW)
        tilt = (pi / 2, 0, 0) if d[1] else (0, pi / 2, 0)
        self.cyl(x + d[0] * .07, y + d[1] * .07, (ESTOP_Z - .02, ESTOP_Z + .02), 0.03, RED, tilt)
        self.sign('estop', x + d[0] * .055, y + d[1] * .055, ESTOP_Z + .2, .26, .16, facing)

    def extinguisher(self, x, wall_y, facing):
        s = 1 if facing == '+y' else -1
        self.cyl(x, wall_y + s * .12, (EXTINGUISHER_Z - .55, EXTINGUISHER_Z - .08), 0.075, RED)
        self.cyl(x, wall_y + s * .12, (EXTINGUISHER_Z - .08, EXTINGUISHER_Z), 0.025, DARK)
        self.sign('fire', x, wall_y + s * .02, 1.75, .35, .35, facing)
        self.outline((x - .45, x + .45), (wall_y, wall_y + .9) if s > 0 else (wall_y - .9, wall_y), RED)

    def exit_door(self, x, wall_y, facing):
        s = 1 if facing == '+y' else -1

        def off(a, b):
            return tuple(sorted((wall_y + s * a, wall_y + s * b)))
        self.box((x - DOOR_W / 2 - .06, x + DOOR_W / 2 + .06), off(0, .02), (0, DOOR_H + .06), WHITE)
        self.box((x - DOOR_W / 2, x + DOOR_W / 2), off(.02, .05), (0, DOOR_H), GREEN)
        self.box((x - .45, x + .45), off(.05, .11), (1.0, 1.06), WHITE)     # push bar
        self.sign('exit', x, wall_y + s * .06, DOOR_H + .32, .75, .36, facing)
        for dx in (-.55, .55):                                              # emergency lights
            self.box((x + dx - .08, x + dx + .08), off(0, .1), (DOOR_H + .25, DOOR_H + .37), WHITE)

    def rack(self, x, y, seed):
        """One pallet rack bay, 2.7 m wide and 1 m deep, three levels."""
        for px in (x, x + 2.7):
            for py in (y, y + .92):
                self.box((px - .04, px + .04), (py, py + .08), (0, 3.0), BLUE, solid=True)
            self.box((px - .07, px + .07), (y - .1, y - .03), (0, .4), YELLOW, solid=True)
        for k, z in enumerate((0.1, 1.2, 2.3)):
            for py in (y, y + .92):
                self.box((x, x + 2.7), (py, py + .05), (z, z + .1), ORANGE)
            self.box((x + .04, x + 2.66), (y + .02, y + .95), (z + .1, z + .12), GREY)
            for j in range(2):
                a, h = x + .12 + 1.27 * j, (.72, .55, .65)[(seed + k + j) % 3]
                self.box((a, a + 1.18), (y + .06, y + .9), (z + .12, z + .24), WOOD)
                self.box((a + .06, a + 1.12), (y + .1, y + .86), (z + .24, z + .24 + h), CARTON)
        self.sign('load', x + 1.35, y - .005, 1.25, .6, .09, '-y')

    def pallet(self, x, y, h):
        self.box((x, x + 1.2), (y, y + .8), (0, .14), WOOD, solid=True)
        self.box((x + .05, x + 1.15), (y + .05, y + .75), (.14, .14 + h), CARTON, solid=True)


def add_warehouse(world, media):
    """Add the warehouse to an SDF <world>, fitted to its conveyor."""
    belt = next(m for m in world.findall('model') if m.get('name') == 'conveyor_belt')
    length = float(belt.find('.//visual/geometry/box/size').text.split()[0])
    bx, by = (float(v) for v in belt.find('pose').text.split()[:2])
    start = bx - length / 2                     # upstream end of the belt
    x0 = min(-7.0, start - 3.0)
    w = Warehouse(media)

    # floor: stretch the picture of the existing ground plane, same colour as before
    ground = next(m for m in world.findall('model') if m.get('name') == 'ground_plane').find('link/visual')
    ground.find('geometry/plane/size').text = f'{X1 - x0:.3f} {Y1 - Y0:.3f}'
    ET.SubElement(ground, 'pose').text = f'{(X1 + x0) / 2:.3f} {(Y0 + Y1) / 2:.3f} 0 0 0 0'

    # walls
    t = .1
    for x, y in (((x0 - t, X1 + t), (Y0 - t, Y0)), ((x0 - t, X1 + t), (Y1, Y1 + t)),
                 ((x0 - t, x0), (Y0, Y1)), ((X1, X1 + t), (Y0, Y1))):
        w.box(x, y, (0, WALL_H), (.80, .82, .84), solid=True)

    # walkway: a loop around the cell and the infeed belt, with a branch to each exit
    south, north, east, west = (-3.4, -3.4 + WALK), (2.5, 2.5 + WALK), (3.0, 3.0 + WALK), (x0 + .4, x0 + .4 + WALK)
    z = (0.001, 0.004)
    door_n, door_s = west[0] + WALK / 2, east[0] + WALK / 2
    w.box((west[0], east[1]), (south[0], south[0] + LINE), z, YELLOW)
    w.box((west[1], east[0]), (south[1] - LINE, south[1]), z, YELLOW)
    w.box((west[1], east[0]), (north[0], north[0] + LINE), z, YELLOW)
    w.box((west[1], east[1]), (north[1] - LINE, north[1]), z, YELLOW)
    w.box((west[0], west[0] + LINE), (south[0], Y1), z, YELLOW)
    w.box((west[1] - LINE, west[1]), (south[1], north[0]), z, YELLOW)
    w.box((west[1] - LINE, west[1]), (north[1], Y1), z, YELLOW)
    w.box((east[1] - LINE, east[1]), (Y0, north[1]), z, YELLOW)
    w.box((east[0], east[0] + LINE), (south[1], north[0]), z, YELLOW)
    w.box((east[0], east[0] + LINE), (Y0, south[0]), z, YELLOW)
    for x, y in ((-1, sum(south) / 2), (-1, sum(north) / 2)):
        w.sign('walkway', x, y, .006, 1.3, .5, 'floor')

    # two exits, at opposite corners
    w.exit_door(door_n, Y1, '-y')
    w.exit_door(door_s, Y0, '+y')

    # robot cell fence
    tunnel = start < TUNNEL_X[0]
    fx, fy = FENCE_X, FENCE_Y
    w.panel('x', fy[1], (fx[0], 0)), w.panel('x', fy[1], (0, fx[1]))
    w.panel('x', fy[0], (fx[0], -.6)), w.panel('x', fy[0], (-.6, GATE[0])), w.panel('x', fy[0], (GATE[1], fx[1]))
    w.panel('y', fx[1], fy)
    if tunnel:
        lo, hi = by - .14, by + .14
        w.panel('y', fx[0], (fy[0], lo)), w.panel('y', fx[0], (hi, fy[1]))
        w.panel('y', fx[0], (lo, hi), (TUNNEL_TOP + .01, FENCE_H))
        for y in ((lo, lo + .01), (hi - .01, hi)):
            w.box(TUNNEL_X, y, (0, TUNNEL_TOP), YELLOW)
        w.box(TUNNEL_X, (lo, hi), (TUNNEL_TOP, TUNNEL_TOP + .01), YELLOW)
    else:
        w.panel('y', fx[0], fy)
    posts = [(x, y) for x in fx for y in fy] + [(0, fy[1]), (-.6, fy[0]), (GATE[0], fy[0]), (GATE[1], fy[0])]
    for x, y in posts:
        w.box((x - .03, x + .03), (y - .03, y + .03), (0, FENCE_H + .05), YELLOW, solid=True)
    w.outline((fx[0] - .4, fx[1] + .4), (fy[0] - .4, fy[1] + .4))

    # gate: orange frame, interlock switch, handle, stripes on the floor
    w.panel('x', fy[0], (GATE[0] + .04, GATE[1] - .04), rgb=ORANGE)
    w.box((GATE[1] - .16, GATE[1] - .04), (fy[0] - .06, fy[0] - .015), (1.25, 1.45), DARK)
    w.box((GATE[1] - .12, GATE[1] - .09), (fy[0] - .07, fy[0] - .015), (.95, 1.15), WHITE)
    w.sign('stripes', sum(GATE) / 2, fy[0] - .2, .006, GATE[1] - GATE[0], .25, 'floor')

    # signs, emergency stops, status light, lockout board
    w.sign('danger', .55, fy[0] - .03, 1.55, .6, .42, '-y')
    w.sign('ppe', -.2, fy[0] - .03, 1.55, .5, .35, '-y')
    w.sign('danger', -1.0, fy[1] + .03, 1.55, .6, .42, '+y')
    w.sign('danger', fx[1] + .03, .2, 1.55, .6, .42, '+x')
    w.sign('danger', fx[0] - .03, -.8, 1.55, .6, .42, '-x')
    w.estop(GATE[0] - .15, fy[0] - .07, '-y')
    w.estop(.15, fy[1] + .07, '+y')
    w.estop(fx[0] - .07, 1.0, '-x')
    for k, rgb in enumerate((GREEN, AMBER, RED)):
        w.cyl(fx[1], fy[0], (FENCE_H + .07 + .09 * k, FENCE_H + .15 + .09 * k), .035, rgb)
    w.box((2.18, 2.34), (fy[0] - .05, fy[0] - .015), (1.2, 1.6), RED)
    w.sign('lockout', 2.26, fy[0] - .055, 1.4, .15, .36, '-y')

    # overhead camera stand
    w.box((-.03, .03), (by - .02, fy[1]), (1.29, 1.33), GREY)
    w.box((-.02, .02), (by - .02, by + .02), (1.275, 1.29), GREY)

    # infeed belt outside the cell: guardrail each side, closed end, stop button and sign
    if tunnel:
        n = max(1, round((fx[0] - start) / 1.5))
        for y in (by - .45, by + .45):
            for k in range(n + 1):
                x = start + (fx[0] - .1 - start) * k / n
                w.box((x - .025, x + .025), (y - .025, y + .025), (0, RAIL_H), YELLOW, solid=True)
            for z in (RAIL_H / 2, RAIL_H - .025):
                w.box((start, fx[0] - .1), (y - .02, y + .02), (z - .025, z + .025), YELLOW)
        w.box((start - .08, start - .005), (by - .14, by + .14), (0, .17), YELLOW)
        w.estop(start, by + .52, '-x')
        w.sign('conveyor', start - .03, by - .45, RAIL_H + .2, .5, .35, '-x')

    # racking on the north wall, staging area in the south
    for k in range(3):
        w.rack(-3.6 + 2.8 * k, Y1 - 1.1, k)
    w.outline((-3.4, .6), (Y0 + .1, -3.6), WHITE)
    for k, h in enumerate((.9, .6, .8)):
        w.pallet(-3.1 + 1.25 * k, Y0 + .25, h)

    # electrical panel on the east wall with its clear floor
    w.box((X1 - .3, X1), (.2, 1.0), (.3, 2.0), GREY, solid=True)
    w.sign('electrical', X1 - .305, .6, 1.5, .4, .28, '-x')
    w.outline((X1 - .3 - PANEL_CLEAR, X1 - .3), (.1, 1.1))

    # fire extinguishers (one by each exit, one mid-way) and first aid
    w.extinguisher(door_n + 1.4, Y1, '-y')
    w.extinguisher(door_s - 1.4, Y0, '+y')
    w.extinguisher(-4.2, Y0, '+y')
    w.box((1.1, 1.5), (Y0, Y0 + .15), (1.2, 1.5), WHITE)
    w.sign('firstaid', 1.3, Y0 + .155, 1.35, .28, .28, '+y')

    world.append(w.model)
