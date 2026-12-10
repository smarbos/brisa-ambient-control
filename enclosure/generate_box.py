#!/usr/bin/env python3
"""La Brisa ambient-control enclosure: finger-jointed 3 mm MDF box, laser cut from one 400 x 400 mm sheet.

Two variants:
  python3 generate_box.py          wall-mounted ("pared")
  python3 generate_box.py mesa     table-top ("mesa")

Writes (mesa files carry "-mesa" in the name):
  box-cut[-mesa]-v<VERSION>.svg    laser file, layer "Engrave" (black fill) + layer "Cut" (red hairline)
  box-model[-mesa]-v<VERSION>.json panel geometry + parts, used by the 3D preview

Pared: the floor goes against the wall (keyholes), the lid faces the room. "Back" wall = top edge
when hung (MQ gas sensors, heat out), "front" wall = bottom edge (220 V cord, USB-C, DHT22 chamber air
inlet). v1.1 adds a closed 220 V compartment on the left (outlet box + phone charger, the cut USB cable
goes to J7), an HC-SR04 proximity sensor through the lid, and vents on every side.
Mesa: the floor sits on the table, the lid is on top. Front wall faces the people in the room (MQ
grilles, heat out through the lid), back wall takes the cables (USB-C, 5V) and the DHT22 chamber
sits in the back-right corner, away from the MQ heaters.

World axes (mm): x = left->right, y = front->back, z = floor->lid. Origin = outer front-left-floor
corner. Each panel is described in "view" coordinates (a right, b up) as seen from the face that gets
engraved (outside for walls and lid, inside for the floor), so text reads correctly on the sheet.
"""
import json
import math
import re
import sys
from pathlib import Path

import segno
from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon
from shapely.geometry import box as rect
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
VARIANT = sys.argv[1] if len(sys.argv) > 1 else "pared"
if VARIANT not in ("pared", "mesa"):
    raise SystemExit("usage: generate_box.py [pared|mesa]")
MESA = VARIANT == "mesa"
SUFFIX = "-mesa" if MESA else ""
VERSION = "1.0" if MESA else "1.1"

T = 3.0            # MDF thickness. Measure your sheet; 3 mm MDF is often 2.8-3.2 mm.
KERF = 0.12        # beam width. Cut path is offset KERF/2 outward, so joints come out tight.
FINGER = 10.0

# Pared v1.1: 220 V comes into the box. A surface outlet box (60 x 55 x 25 mm, 60 along x, 55 along z)
# sits at the bottom of a left-hand power compartment with its back on the bottom wall; the mains cord
# enters straight through that wall into the outlet box. A phone charger (40 x 52 x 26) plugs in and
# points up; its straight USB-A plug runs to ~140 mm from the outlet box's back before the cable can
# bend, then the cut cable (5V + GND only) passes the partition to the board's J7 screw terminal.
# The main compartment to the right of the partition is the v1.0 interior (150 wide).
OUTLET_W, OUTLET_H, OUTLET_D = 60.0, 55.0, 25.0
CHARGER_W, CHARGER_L, CHARGER_H = 40.0, 52.0, 26.0
POWER_RUN = 140.0                        # outlet back -> where the USB cable can start to bend
PW = 0.0 if MESA else OUTLET_W + 2.0     # power compartment inner width (x)
PX0 = T + PW                             # partition slab, x start (pared)
XO = T if MESA else PX0 + T              # main compartment air, x start
IW = 150.0 + (0.0 if MESA else PW + T)
ID = 135.0 if MESA else 155.0            # pared: POWER_RUN + room for the cable to turn
IH = 42.0 if MESA else 60.0              # pared: the outlet box stands 55 mm tall under the lid strips
OW, OD, OH = IW + 2 * T, ID + 2 * T, IH + T
if not MESA and OUTLET_H + 2 > IH - T:
    raise SystemExit("FAIL power: the outlet box runs into the lid strips")
if not MESA and POWER_RUN + 12 > ID:
    raise SystemExit("FAIL power: no room for the USB cable to turn at the top")
SHEET = 400.0
MARGIN, GAP = 3.0, 3.0

# DHT22 chamber in a right-hand corner, walls A (along x) and B (along y).
# Pared: front-right (bottom-right when hung). Mesa: back-right, away from the MQ heaters at the front.
CH_W, CH_D = 38.0, 46.0
CH_X0 = OW - T - CH_W
WB_X0 = CH_X0 - T
CH_Y0 = OD - T - CH_D if MESA else T     # chamber air, y start
WA_Y0 = CH_Y0 - T if MESA else T + CH_D  # wall A slab, y start
WB_U0, WB_U1 = (WA_Y0, OD - T) if MESA else (T, T + CH_D + T)  # wall B extent along y

# Main board: 100 x 90 blank, USB-C end of the ESP32 toward the front wall (pared) or back wall (mesa,
# board turned 180 degrees, which also mirrors where the DevKit sits left-right).
PCB = (T + 3, OD - T - 3 - 90.0, 100.0, 90.0) if MESA else (XO + 3, T + 3, 100.0, 90.0)
DESIGN_X0 = PCB[0] + 2.0                 # where the 96 x 60 etched design starts on the blank (x)
STANDOFF = 6.0
_ESP_DX = 2.0 + 67.5 + 25.4 / 2          # DevKit centre from the blank's edge, from pcb/generate_pcb.py
ESP_USB_X = PCB[0] + PCB[2] - _ESP_DX if MESA else DESIGN_X0 + 67.5 + 25.4 / 2
USB_Z = T + STANDOFF + 1.6 + 8.5 + 1.6 + 1.6   # floor + standoff + board + socket + DevKit + half plug
USB_W, USB_H = 20.0, 12.0
J7_Y = T + 14.0                          # pared: 5V screw terminal, near the front-left of the board
J7_X = PCB[0] + PCB[2] - 2.0 - 22.5      # mesa: same terminal after the 180 degree turn

MQ = [(XO + 32.0, "CO", "MQ-7"), (XO + 80.0, "HUMO", "MQ-2")]  # world x, label, part
MQ_Z = T + IH / 2
if MESA:
    MIC_XY = (OW - T - 20, T + 62)
    BUZ_XY = (OW - T - 20, T + 30)
else:
    MIC_XY = (OW - T - 20, T + 108)
    BUZ_XY = (OW - T - 20, T + 78)
# Pared: two keyholes near the top edge, far apart (the charger adds weight on the left)
KEYHOLES = [(T + 37, OD - T - 33), (OW - T - 22, OD - T - 33)]

# Pared: HC-SR04 ultrasonic proximity sensor behind the lid, its two 16 mm transducers through it
# (module 45 x 20 mm, transducer centres 26 mm apart, ~12 mm tall above the module's board)
HC_XY = (OW - T - 8.4 - 22.5 - 1.5, T + 132)
HC_PITCH, HC_HOLE, HC_W, HC_D, HC_CAN = 26.0, 16.6, 45.0, 20.0, 12.0
# Pared: the cut USB cable crosses the partition through a hole near the top, past the plug's end
CABLE_HOLE = (OD - T - 8, T + OUTLET_H / 2, 8.0)   # world y, z, diameter
CORD_HOLE = (T + 1 + OUTLET_W / 2, T + 1 + OUTLET_H / 2, 9.0)  # world x, z, diameter: 220 V cord
LIP_W, LIP_CLR = 8.0, 0.4
SLOT = 2.5

# QR to the public page about the sensors, with the address engraved under it. Laser-engraved
# modules come out dark on the light MDF, the normal QR polarity. Error correction M: version 3,
# 29 x 29 modules, so 1 mm modules make a 29 mm code. Keep 4 modules of blank wood around it.
QR_URL = "https://sensores.labrisa.com.ar"
QR_TEXT = "sensores.labrisa.com.ar"

FONT = FontProperties(family="DejaVu Sans", weight="bold")


def segs(a0, a1):
    n = max(3, round((a1 - a0) / FINGER))
    n += n % 2 == 0
    w = (a1 - a0) / n
    return [(a0 + i * w, a0 + (i + 1) * w, i) for i in range(n)]


def text(s, cx, cy, size):
    tp = TextPath((0, 0), s, size=size, prop=FONT)
    shape = Polygon()
    for r in tp.to_polygons():
        if len(r) >= 3:
            shape = shape.symmetric_difference(Polygon(r).buffer(0))
    x0, y0, x1, y1 = shape.bounds
    return affinity.translate(shape, cx - (x0 + x1) / 2, cy - (y0 + y1) / 2)


def text_line(s, cx, baseline, size):
    """Centred horizontally, sitting on a baseline (keeps a multi-line block evenly spaced)."""
    tp = TextPath((0, 0), s, size=size, prop=FONT)
    raw = Polygon()
    for r in tp.to_polygons():
        if len(r) >= 3:
            raw = raw.symmetric_difference(Polygon(r).buffer(0))
    rx0, _, rx1, _ = raw.bounds
    return affinity.translate(raw, cx - (rx0 + rx1) / 2, baseline)


def qr_code(cx, bottom, module):
    """QR_URL's dark modules as one shape, centred on cx with its bottom edge at `bottom` (b-up)."""
    rows = [list(row) for row in segno.make(QR_URL, error="m", micro=False).matrix_iter(border=0)]
    n = len(rows)
    x0 = cx - n * module / 2
    return unary_union([rect(x0 + c * module, bottom + (n - 1 - r) * module, x0 + (c + 1) * module,
                             bottom + (n - r) * module)
                        for r, row in enumerate(rows) for c, dark in enumerate(row) if dark])


def ring(x0, y0, x1, y1, w=0.25):
    return rect(x0, y0, x1, y1).exterior.buffer(w, join_style=2)


def vslots(a_list, b0, b1):
    return [rect(a - SLOT / 2, b0, a + SLOT / 2, b1) for a in a_list]


def frange(a, b, step):
    out = []
    while a <= b + 1e-9:
        out.append(round(a, 3))
        a += step
    return out


def grille(cx, cy, radius, hole_d=2.6, pitch=4.2):
    """Round holes on a hex grid inside a circle."""
    holes, row = [], 0
    y = -radius
    while y <= radius + 1e-9:
        off = pitch / 2 if row % 2 else 0.0
        x = -radius + off
        while x <= radius + 1e-9:
            if math.hypot(x, y) + hole_d / 2 <= radius:
                holes.append(Point(cx + x, cy + y).buffer(hole_d / 2, quad_segs=8))
            x += pitch
        y += pitch * math.sqrt(3) / 2
        row += 1
    return holes


def keyhole(x, y):
    return unary_union([Point(x, y).buffer(4.2, quad_segs=16), rect(x - 2.1, y, x + 2.1, y + 10),
                        Point(x, y + 10).buffer(2.1, quad_segs=12)])


def wave(x0, x1, y, amp, period, width):
    """A sine line from x0 to x1 around y, `width` thick with round ends (a slot or an engraved line)."""
    n = max(8, int((x1 - x0) / 0.8))
    pts = [(x0 + (x1 - x0) * i / n, y + amp * math.sin(2 * math.pi * (x1 - x0) * i / n / period)) for i in range(n + 1)]
    return LineString(pts).buffer(width / 2, quad_segs=6)


def svg_art(path, x0, y0, height):
    """A single-path (M/L/Z only, evenodd) SVG as one shape, scaled to `height` mm, bottom-left at x0, y0
    in b-up coordinates."""
    src = Path(path).read_text()
    vb = [float(v) for v in re.search(r'viewBox="([^"]+)"', src).group(1).split()]
    d = re.search(r'\sd="([^"]+)"', src).group(1)
    shape = Polygon()
    for sub in re.findall(r"M([^MZ]+)Z", d):
        nums = [float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", sub)]
        pts = list(zip(nums[0::2], nums[1::2]))
        if len(pts) >= 3:
            shape = shape.symmetric_difference(Polygon(pts).buffer(0))
    s = height / vb[3]
    shape = affinity.scale(shape, s, -s, origin=(0, 0))      # SVG is y-down; panels are b-up
    bx0, by0, _, _ = shape.bounds
    return affinity.translate(shape, x0 - bx0, y0 - by0)


def arrow_up(cx, cy, s=6.0):
    return unary_union([Polygon([(cx - s, cy), (cx + s, cy), (cx, cy + s * 1.2)]),
                        rect(cx - s * 0.3, cy - s * 1.4, cx + s * 0.3, cy + 0.1)])


# ---------- panel outlines in local coords ----------
def front_back_local():  # u = x, v = z
    g = [rect(T, T, OW - T, OH)]
    g += [rect(x0, 0, x1, T) for x0, x1, i in segs(T, OW - T) if i % 2]
    for x0, x1 in ((0, T), (OW - T, OW)):
        g += [rect(x0, z0, x1, z1) for z0, z1, i in segs(T, OH) if i % 2 == 0]
    return unary_union(g)


def side_local():  # u = y, v = z
    g = [rect(T, T, OD - T, OH)]
    g += [rect(y0, 0, y1, T) for y0, y1, i in segs(T, OD - T) if i % 2]
    for y0, y1 in ((0, T), (OD - T, OD)):
        g += [rect(y0, z0, y1, z1) for z0, z1, i in segs(T, OH) if i % 2]
    return unary_union(g)


def bottom_local():  # u = x, v = y
    g = [rect(T, T, OW - T, OD - T)]
    g += [rect(x, y, x + T, y + T) for x in (0, OW - T) for y in (0, OD - T)]
    for y0, y1 in ((0, T), (OD - T, OD)):
        g += [rect(x0, y0, x1, y1) for x0, x1, i in segs(T, OW - T) if i % 2 == 0]
    for x0, x1 in ((0, T), (OW - T, OW)):
        g += [rect(x0, y0, x1, y1) for y0, y1, i in segs(T, OD - T) if i % 2 == 0]
    return unary_union(g)


panels = []

# Pared: the seaside decoration (art/decor_spec.json, from the "Caja La Brisa decorada" design) replaces
# the openings and engraving of the lid and the four side panels, in each panel's own view frame. It keeps
# every functional opening where the code below puts it (HC-SR04, mic, buzzer, MQ clusters, 220 V cord
# hole) and only reshapes the vents: suns round the MQ sensors, wavy slots, bubble inlets for the DHT22.
# One change from the design: the 220 V enamel sign on the left side is dropped, and its lettering and
# bolt are engraved under the cord hole on the bottom wall instead.
DECOR_FILE = HERE / "art" / "decor_spec.json"
DECOR = {} if MESA or not DECOR_FILE.exists() else json.loads(DECOR_FILE.read_text())["panels"]
SIGN_PARTS = range(1, 17)                # left panel engraving: the sign (dark plate, ring, counters)


def decor_polys(items, drop=()):
    return [Polygon(e["outer"], e["holes"]).buffer(0) for i, e in enumerate(items) if i not in drop]


def warning_from_sign(items, box):
    """The sign's light parts (PELIGRO 220 V, DESENCHUFAR ANTES DE ABRIR, the rule, the bolt) as positive
    engraving, scaled to fit `box` (x0, y0, x1, y1) and centred in it."""
    plate = Polygon(items[15]["outer"], items[15]["holes"])
    counters = unary_union([Polygon(items[i]["outer"]) for i in range(1, 15)])
    marks = unary_union([Polygon(r) for r in plate.interiors]).difference(counters)
    mx0, my0, mx1, my1 = marks.bounds
    s = min((box[2] - box[0]) / (mx1 - mx0), (box[3] - box[1]) / (my1 - my0))
    marks = affinity.scale(marks, s, s, origin=(mx0, my0))
    w, h = (mx1 - mx0) * s, (my1 - my0) * s
    return affinity.translate(marks, (box[0] + box[2] - w) / 2 - mx0, (box[1] + box[3] - h) / 2 - my0)


ART_DARK = 259                           # lid engraving: the dark area inside the artwork's arch


def sun_ray_vents(items, inset=0.5, min_w=1.2, min_area=2.0):
    """The sun rays behind the sea lions, cut through as vents. The artwork's dark area is one shape
    (rays + the thin arch line + both sea lions + the ground): drop the arch line, split it into pieces,
    leave out the three big ones (the sea lions and the ground) and the bits on the horizon, and cut each
    ray `inset` mm inside its engraved edge, so a dark rim stays and the wood between rays gets wider.
    Tips narrower than `min_w` stay engraved."""
    art = Polygon(items[ART_DARK]["outer"], items[ART_DARK]["holes"])
    core = art.intersection(Polygon(items[ART_DARK]["outer"]).buffer(-1.0)).buffer(-0.3).buffer(0.3)
    pieces = sorted(getattr(core, "geoms", [core]), key=lambda g: -g.area)[3:]
    rays = [g for g in pieces if g.area > 5 and g.bounds[1] > 40]
    vents = []
    for r in rays:
        v = r.buffer(-inset).buffer(-min_w / 2).buffer(min_w / 2)
        vents += [g for g in getattr(v, "geoms", [v]) if g.area >= min_area]
    return vents


# Lid notice wording (replaces the design's lines; same font and size: Inter SemiBold 2.85 mm, OFL,
# in art/fonts). The notice's frame and the AVISO heading stay from the design.
NOTICE_TEXT = ["Este aparato detecta niveles de ruido.", "No graba ni escucha.",
               "Sólo detecta sonidos de alto volumen", "y da aviso al administrador."]
NOTICE_FONT = FontProperties(fname=str(HERE / "art" / "fonts" / "Inter-SemiBold.ttf"))
NOTICE_FRAME = (188, 189)                # lid engraving: the notice's two frame rings
NOTICE_BODY_BOX = (100.0, 8.0, 190.0, 42.0)   # x0, y0, x1, y1: the body text sits inside, under AVISO


def notice_body_parts(items):
    x0, y0, x1, y1 = NOTICE_BODY_BOX
    return {i for i, e in enumerate(items) if i not in NOTICE_FRAME
            and (lambda b: b[0] > x0 and b[1] > y0 and b[2] < x1 and b[3] < y1)(Polygon(e["outer"]).bounds)}


def notice_body(items, size=2.85, step=6.0):
    """NOTICE_TEXT as centred lines, the block centred where the design's body text was."""
    old = unary_union([Polygon(items[i]["outer"]) for i in notice_body_parts(items)])
    ox0, oy0, ox1, oy1 = old.bounds
    lines = []
    for k, s in enumerate(NOTICE_TEXT):
        g = Polygon()
        for r in TextPath((0, 0), s, size=size, prop=NOTICE_FONT).to_polygons():
            if len(r) >= 3:
                g = g.symmetric_difference(Polygon(r).buffer(0))
        bx0, _, bx1, _ = g.bounds
        lines.append(affinity.translate(g, -(bx0 + bx1) / 2, -k * step))
    block = unary_union(lines)
    bx0, by0, bx1, by1 = block.bounds
    block = affinity.translate(block, (ox0 + ox1) / 2, (oy0 + oy1) / 2 - (by0 + by1) / 2)
    if block.bounds[0] < NOTICE_BODY_BOX[0] + 8 or block.bounds[2] > NOTICE_BODY_BOX[2] - 8:
        raise SystemExit(f"FAIL notice: a line is too wide for the frame ({block.bounds})")
    return block


# Side labels are gone: the only text left on the walls is "220 V" + its bolt by the power inlet.
AIR_LABEL = range(1, 17)                 # front/right: wind icon + "ENTRADA DE AIRE"
FRONT_ENTRADA = range(24, 31)            # front: the word "ENTRADA" before "220 V"
FRONT_220V = (34, 33, 32, 23)            # front: "2", "2", "0", "V"
BACK_LABELS = range(109, 138)            # back: CARGADOR, SALIDA DE CALOR, CO, HUMO + their icons

DECOR_DROP = {"left": set(SIGN_PARTS),
              "front": set(AIR_LABEL) | set(FRONT_ENTRADA) | set(FRONT_220V),
              "right": set(AIR_LABEL),
              "back": set(BACK_LABELS)}
DECOR_EXTRA = {}
DECOR_HOLES = {}
if DECOR:
    # "220 V" slides left into the space "ENTRADA" left, so it sits right next to the bolt.
    fr = DECOR["front"]["replace_engrave"]
    shift = min(p[0] for p in fr[FRONT_ENTRADA[-1]]["outer"]) - min(p[0] for p in fr[FRONT_220V[0]]["outer"])
    DECOR_EXTRA["front"] = [affinity.translate(p, shift, 0)
                            for p in decor_polys([fr[i] for i in FRONT_220V])]
    DECOR_HOLES["lid"] = sun_ray_vents(DECOR["lid"]["replace_engrave"])
    DECOR_DROP["lid"] = notice_body_parts(DECOR["lid"]["replace_engrave"])
    DECOR_EXTRA["lid"] = [notice_body(DECOR["lid"]["replace_engrave"])]

# Pared: the lid locates on a skirt: short strips standing on edge just inside the walls, their tabs
# pressed into slots through the lid like every other joint, so nothing is glued. The skirt hangs
# SKIRT_H below the lid, clear of the wall vents (they stop 9 mm under it); the left run starts past the
# outlet box, which stands nearly to the lid in the 220 V corner. Each run: (axis, fixed coordinate of
# the slab's near face, u0, u1) with u along x ("x") or along y ("y").
SKIRT_H = 7.0
SKIRTS, LID_SLOTS = {}, []
if not MESA:
    _c = LIP_CLR
    _ye, _xr = OD - T - _c, OW - T - _c - T
    # No run along the top (back) wall: its tabs would break the awning along the lid's top edge.
    # Hung, the lid's weight sits the front run on the bottom wall, and the side screws hold it.
    SKIRTS = {"skirt front": ("x", T + _c, XO + _c, WB_X0 - _c),
              "skirt left": ("y", T + _c, T + OUTLET_D + 3, _ye),
              "skirt right": ("y", _xr, WA_Y0 + T + _c, _ye)}
    if SKIRT_H > 9 - 1:
        raise SystemExit("FAIL skirt: it covers the wall vents, which stop 9 mm under the lid")
    for _n, (_ax, _f, _u0, _u1) in SKIRTS.items():
        for _a0, _a1, _i in segs(_u0, _u1):
            if _i % 2:
                LID_SLOTS.append(rect(_a0, _f, _a1, _f + T) if _ax == "x" else rect(_f, _a0, _f + T, _a1))
    DECOR_HOLES["lid"] = DECOR_HOLES.get("lid", []) + LID_SLOTS


def skirt_local(u0, u1):  # u along the run, v = z; tabs on top go up through the lid
    return unary_union([rect(u0, OH - SKIRT_H, u1, OH)] +
                       [rect(a0, OH - 0.01, a1, OH + T) for a0, a1, i in segs(u0, u1) if i % 2])


def add_panel(name, shape, holes, engrave, origin, A, B, N, ew, explode, group="box", notch=()):
    if name in DECOR:
        holes = [Polygon(r).buffer(0) for r in DECOR[name]["replace_holes"]] + DECOR_HOLES.get(name, [])
        if DECOR[name]["replace_engrave"] != "keep":
            engrave = decor_polys(DECOR[name]["replace_engrave"], DECOR_DROP.get(name, ())) + \
                DECOR_EXTRA.get(name, [])
    for h in holes:
        if not shape.buffer(-1.5).contains(h):
            raise SystemExit(f"FAIL {name}: hole {h.bounds} too close to an edge or joint")
    hs = unary_union(list(holes) + list(notch))
    cut = shape.difference(hs) if (holes or notch) else shape
    eng = unary_union(engrave).intersection(cut) if engrave else Polygon()
    if not eng.is_empty and eng.buffer(-0.05).intersects(hs):
        raise SystemExit(f"FAIL {name}: engraving runs into a hole")
    panels.append(dict(name=name, shape=cut.simplify(0.001), engrave=eng, origin=origin, A=A, B=B, N=N,
                       ew=ew, explode=explode, group=group))


# Chamber walls, two tabs each into the floor; wall B has a notch on the lid edge for the DHT cable,
# at its wall-A end
WB_TABS = [CH_Y0 + CH_D * 0.25, CH_Y0 + CH_D * 0.75]
WA_TABS = [CH_X0 + CH_W * 0.3, CH_X0 + CH_W * 0.7]
wb = unary_union([rect(WB_U0, T, WB_U1, OH)] + [rect(c - 5, 0, c + 5, T) for c in WB_TABS])
WB_NOTCH = rect(WA_Y0 + T + 4, OH - 7, WA_Y0 + T + 14, OH + 1) if MESA else \
    rect(T + CH_D - 14, OH - 7, T + CH_D - 4, OH + 1)
add_panel("wall B", wb, [], [], (WB_X0, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), 0, (0, 0, 0.35),
          notch=[WB_NOTCH])
wa = unary_union([rect(CH_X0, T, OW - T, OH)] + [rect(c - 5, 0, c + 5, T) for c in WA_TABS])
add_panel("wall A", wa, [], [], (0, WA_Y0, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0), 0, (0, 0, 0.35))
px, py, pw, pd = PCB
CH_SLOTS = [rect(WB_X0, c - 5, WB_X0 + T, c + 5) for c in WB_TABS] + \
    [rect(c - 5, WA_Y0, c + 5, WA_Y0 + T) for c in WA_TABS]

# Privacy notice on the room-facing lid
NOTICE_LINES = ["Este aparato solo detecta niveles de ruido,",
                "no graba ni escucha, solo detecta volúmenes",
                "altos de ruido en horarios determinados",
                "y da aviso al administrador."]
NOTICE_SIZE, NOTICE_STEP = 3.0, 6.2
NX0, NX1, NY0, NY1 = (6.0, 110.0, 44.0, 85.0) if MESA else (XO + 37.0, XO + 112.0, 9.0, 54.0)
if not MESA:  # pared v1.1: the artwork takes the left of the lid, so the notice is narrower
    NOTICE_LINES = ["Este aparato detecta niveles de ruido.", "No graba ni escucha.",
                    "Sólo detecta sonidos de alto volumen", "y da aviso al administrador."]
    NOTICE_SIZE, NOTICE_STEP = 2.8, 6.0
NOTICE = [ring(NX0, NY0, NX1, NY1, 0.3), text("AVISO", (NX0 + NX1) / 2, NY1 - 6, 4.2)]
NOTICE += [text_line(s, (NX0 + NX1) / 2, NY1 - 15.5 - k * NOTICE_STEP, NOTICE_SIZE)
           for k, s in enumerate(NOTICE_LINES)]
if not MESA and NOTICE[-1].bounds[1] < NY0 + 2:
    raise SystemExit("FAIL notice: the last line runs into the frame")
for g in NOTICE[2:]:
    if g.bounds[0] < NX0 + 2 or g.bounds[2] > NX1 - 2:
        raise SystemExit(f"FAIL notice: a line is wider than its frame ({g.bounds[0]:.1f}-{g.bounds[2]:.1f})")

LABELS = {"front": "Frente" if MESA else "Lateral inferior", "back": "Trasera" if MESA else "Lateral superior",
          "left": "Lateral izquierdo" if MESA else "Lateral izquierdo (220 V)", "right": "Lateral derecho",
          "wall P": "Pared del compartimiento de 220 V", "strip back 220": "Listón de la tapa",
          "floor": "Base (sobre la mesa)" if MESA else "Fondo (contra la pared)", "lid": "Tapa",
          "wall B": "Pared de la cámara B", "wall A": "Pared de la cámara A",
          "strip back": "Listón de la tapa", "strip front": "Listón de la tapa",
          "strip left": "Listón de la tapa", "strip right": "Listón de la tapa"}
LABELS.update({n: "Faldón de la tapa" for n in SKIRTS})

if MESA:
    # Front = faces the room (seen from outside: a = x, b = z): MQ grilles
    fr_holes, fr_eng = [], []
    for x, label, _ in MQ:
        fr_holes += grille(x, MQ_Z, 10.0)
        fr_eng.append(text(label, x, MQ_Z + 15.5, 3.4))
    QR_CX = (OW - T + 106) / 2 + 2       # right of the HUMO grille, facing the room
    # 0.9 mm modules (26 mm): the wall is only 45 mm tall, and its laser-cut top edge comes out
    # dark, so the code needs ~7 mm of clear wood above it as well as below.
    fr_eng.append(qr_code(QR_CX, 11.5, 0.9))
    fr_eng.append(text(QR_TEXT, QR_CX, 6.6, 2.4))
    add_panel("front", front_back_local(), fr_holes, fr_eng, (0, 0, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0),
              0, (0, -1, 0))

    # Back = cables (seen from outside: a = OW - x): USB-C, 5V notch, chamber inlets low
    bk_holes = [rect(OW - ESP_USB_X - USB_W / 2, USB_Z - USB_H / 2, OW - ESP_USB_X + USB_W / 2, USB_Z + USB_H / 2)]
    bk_holes += vslots([OW - x for x in frange(CH_X0 + 7, OW - T - 6, 6)], T + 5, T + 22)
    bk_notch = [rect(OW - J7_X - 6, OH - 10, OW - J7_X + 6, OH + 1)]
    bk_eng = [text("USB-C", OW - ESP_USB_X, USB_Z + USB_H / 2 + 5, 3.2),
              text("ENTRADA 5V", OW - J7_X, OH - 15, 3.2),
              text("ENTRADA DE AIRE", OW - (CH_X0 + CH_W / 2), T + 27, 2.4)]
    add_panel("back", front_back_local(), bk_holes, bk_eng, (OW, OD - T, 0), (-1, 0, 0), (0, 0, 1),
              (0, 1, 0), T, (0, 1, 0), notch=bk_notch)

    # Left (seen from outside: a = OD - y): high vents beside the MQ heaters
    lf_shape = affinity.scale(side_local(), -1, 1, origin=(OD / 2, 0))
    lf_holes = vslots([OD - y for y in frange(T + 8, T + 38, 6)], OH - 20, OH - 8)
    add_panel("left", lf_shape, lf_holes, [], (0, OD, 0), (0, -1, 0), (0, 0, 1), (1, 0, 0), 0, (-1, 0, 0))

    # Right (seen from outside: a = y): chamber inlets low, at the back end
    rt_holes = vslots(frange(CH_Y0 + 8, OD - T - 5, 6), T + 5, T + 22)
    rt_eng = [text("ENTRADA DE AIRE", CH_Y0 + CH_D / 2, T + 27, 2.8)]
    add_panel("right", side_local(), rt_holes, rt_eng, (OW - T, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), T,
              (1, 0, 0))

    # Floor = on the table (seen from inside: a = x, b = y)
    bt_eng = [ring(px, py, px + pw, py + pd), text("PLACA PRINCIPAL 100 x 90", px + pw / 2, py + pd / 2 + 5, 4.0),
              text("lado USB-C del ESP32 hacia este borde", px + pw / 2, py + pd - 6, 2.4),
              text("perforar M3 usando los agujeros de la placa", px + pw / 2, py + pd / 2 - 2, 2.4),
              text("FRENTE", px + pw / 2, T + 30, 4.0), text("DHT22", CH_X0 + CH_W / 2, CH_Y0 + CH_D / 2, 3.4)]
    add_panel("floor", bottom_local(), CH_SLOTS, bt_eng, (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, -1))

    # The lid's warning plaque carries the QR too: code and address on the left, the notice
    # (same words, shorter lines) on the right, one frame around both.
    PX0, PX1, PY0, PY1 = 4.0, 112.0, 40.0, 86.0
    PLAQUE_QR_X, PLAQUE_TEXT_X0 = 23.0, 43.0
    PLAQUE_LINES = ["Este aparato solo detecta niveles", "de ruido, no graba ni escucha, solo",
                    "detecta volúmenes altos de ruido en", "horarios determinados y da aviso al",
                    "administrador."]
    plaque_tx = (PLAQUE_TEXT_X0 + PX1 - 2) / 2
    MESA_PLAQUE = [ring(PX0, PY0, PX1, PY1, 0.3), qr_code(PLAQUE_QR_X, 50.0, 0.9),
                   text(QR_TEXT, PLAQUE_QR_X, 45.0, 2.4), text("AVISO", plaque_tx, PY1 - 6, 4.2)]
    MESA_PLAQUE += [text_line(s, plaque_tx, PY1 - 15 - k * 5.6, 2.8) for k, s in enumerate(PLAQUE_LINES)]
    for g in MESA_PLAQUE[3:]:
        if g.bounds[0] < PLAQUE_TEXT_X0 or g.bounds[2] > PX1 - 2 or g.bounds[1] < PY0 + 2:
            raise SystemExit(f"FAIL plaque: text outside its column ({g.bounds})")
    if MESA_PLAQUE[2].bounds[0] < PX0 + 1 or MESA_PLAQUE[2].bounds[2] > PLAQUE_TEXT_X0 - 2:
        raise SystemExit("FAIL plaque: the address under the QR runs into the frame or the text")

    # Lid = on top, read from the front (seen from above: a = x, b = y)
    ld_holes = [rect(CH_X0 + 6, y - SLOT / 2, OW - T - 6, y + SLOT / 2) for y in frange(CH_Y0 + 6, OD - T - 9, 6)]
    ld_holes += vslots(frange(T + 14, T + 98, 6), T + 13, T + 31)      # MQ heat out, above the cans
    ld_holes += grille(*MIC_XY, 6.5, hole_d=2.0, pitch=3.4) + grille(*BUZ_XY, 7.5, hole_d=2.4, pitch=4.0)
    ld_eng = [text("LA BRISA", 58, OD - 22, 11.0), text("CONTROL AMBIENTAL", 58, OD - 34, 3.4),
              text("SALIDA DE CALOR", T + 56, 10.0, 2.8),   # under the slots, on the front side
              text("MICRÓFONO", MIC_XY[0], MIC_XY[1] - 11, 2.8), text("ALARMA", BUZ_XY[0], BUZ_XY[1] - 12, 3.0),
              text("TEMP. / HUMEDAD", CH_X0 + CH_W / 2, WA_Y0 - 5, 2.8)] + MESA_PLAQUE
    add_panel("lid", rect(0, 0, OW, OD), ld_holes, ld_eng, (0, 0, OH), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, 2.2), group="lid")

else:
    # Partition between the 220 V compartment and the main one: three tabs into the floor, and a hole
    # near the top for the cut USB cable (thread its stripped end through before wiring it to J7)
    WP_TABS = [T + ID * 0.2, T + ID * 0.5, T + ID * 0.8]
    wp = unary_union([rect(T, T, OD - T, OH)] + [rect(c - 5, 0, c + 5, T) for c in WP_TABS])
    add_panel("wall P", wp, [Point(CABLE_HOLE[0], CABLE_HOLE[1]).buffer(CABLE_HOLE[2] / 2, quad_segs=16)], [],
              (PX0, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), 0, (0, 0, 0.35))
    MAIN_SLOTS_Z = (T + 7, OH - 9)       # tall vent slots on the main compartment's walls

    # Front = bottom edge when hung (seen from outside: a = x, b = z): 220 V cord, vents. No USB-C
    # opening: the ESP32 is flashed by opening the box and taking it off its socket.
    fr_holes = vslots(frange(CH_X0 + 7, OW - T - 6, 6), T + 5, T + 22)
    fr_holes += vslots(frange(XO + 8, WB_X0 - 4, 6), *MAIN_SLOTS_Z)
    fr_holes.append(Point(CORD_HOLE[0], CORD_HOLE[1]).buffer(CORD_HOLE[2] / 2, quad_segs=16))
    fr_eng = [text("ENTRADA DE AIRE", CH_X0 + CH_W / 2, T + 27, 2.4),
              text("ENTRADA 220 V", CORD_HOLE[0], CORD_HOLE[1] + CORD_HOLE[2] / 2 + 6, 3.0),
              text("PELIGRO 220 V", CORD_HOLE[0], CORD_HOLE[1] - CORD_HOLE[2] / 2 - 7, 3.4),
              text("DESENCHUFAR ANTES DE ABRIR", CORD_HOLE[0], CORD_HOLE[1] - CORD_HOLE[2] / 2 - 13, 2.2)]
    add_panel("front", front_back_local(), fr_holes, fr_eng, (0, 0, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0),
              0, (0, -1, 0))

    # Back = top edge when hung (seen from outside: a = OW - x): MQ grilles, heat vents across the
    # main compartment, and short slots over the charger
    bk_holes, bk_eng = [], []
    for x, label, _ in MQ:
        bk_holes += grille(OW - x, MQ_Z, 10.0)
        bk_eng.append(text(label, OW - x, MQ_Z + 15.5, 3.4))
    HEAT_X0 = XO + 103
    bk_holes += vslots([OW - x for x in frange(HEAT_X0, OW - T - 10, 6)], T + 8, OH - 9)
    bk_holes += vslots([OW - x for x in frange(XO + 6, MQ[0][0] - 14, 6)], T + 8, OH - 9)
    bk_holes += vslots([OW - x for x in frange(MQ[0][0] + 14, MQ[1][0] - 14, 6)], T + 8, OH - 9)
    bk_holes += vslots([OW - x for x in frange(T + 9, PX0 - 7, 6)], T + 14, OH - 14)
    bk_eng.append(text("SALIDA DE CALOR", OW - (HEAT_X0 + OW - T - 10) / 2, OH - 4.5, 2.8))
    add_panel("back", front_back_local(), bk_holes, bk_eng, (OW, OD - T, 0), (-1, 0, 0), (0, 0, 1),
              (0, 1, 0), T, (0, 1, 0))

    # Left = outside of the 220 V compartment (seen from outside: a = OD - y): warning, charger heat out
    lf_shape = affinity.scale(side_local(), -1, 1, origin=(OD / 2, 0))
    lf_holes = vslots([OD - y for y in frange(OD - T - 40, OD - T - 8, 6)], T + 14, OH - 14)
    add_panel("left", lf_shape, lf_holes, [], (0, OD, 0), (0, -1, 0), (0, 0, 1), (1, 0, 0), 0, (-1, 0, 0))

    # Right (seen from outside: a = y): chamber inlets low, then vents along the rest
    rt_holes = vslots(frange(T + 8, T + CH_D - 5, 6), T + 5, T + 22)
    rt_holes += vslots(frange(WA_Y0 + T + 8, OD - T - 8, 6), *MAIN_SLOTS_Z)
    rt_eng = [text("ENTRADA DE AIRE", T + CH_D / 2, T + 27, 2.8)]
    add_panel("right", side_local(), rt_holes, rt_eng, (OW - T, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), T,
              (1, 0, 0))

    # Floor = against the wall (seen from inside: a = x, b = y)
    ox0, cx_ = T + 1, T + 1 + OUTLET_W / 2
    bt_holes = CH_SLOTS + [rect(PX0, c - 5, PX0 + T, c + 5) for c in WP_TABS] + [keyhole(x, y) for x, y in KEYHOLES]
    bt_eng = [ring(px, py, px + pw, py + pd), text("PLACA PRINCIPAL 100 x 90", px + pw / 2, py + pd / 2 + 5, 4.0),
              text("lado USB-C del ESP32 hacia este borde", px + pw / 2, py + 6, 2.4),
              text("perforar M3 usando los agujeros de la placa", px + pw / 2, py + pd / 2 - 2, 2.4),
              arrow_up(XO + 69, OD - T - 16), text("ARRIBA", XO + 90, OD - T - 15, 4.0),
              text("DHT22", CH_X0 + CH_W / 2, T + CH_D / 2, 3.4),
              ring(ox0, T, ox0 + OUTLET_W, T + OUTLET_D), text("TOMA 220 V", cx_, T + OUTLET_D / 2, 3.4),
              ring(cx_ - CHARGER_W / 2, T + OUTLET_D, cx_ + CHARGER_W / 2, T + OUTLET_D + CHARGER_L),
              text("CARGADOR", cx_, T + OUTLET_D + CHARGER_L / 2, 3.0)]
    add_panel("floor", bottom_local(), bt_holes, bt_eng, (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, -1))

    # Lid = faces the room and is always on view (seen from outside: a = x, b = y). Left: the Mar del
    # Plata sea-lion artwork, over the 220 V compartment (no holes there). Right: the notice, the QR,
    # and the sensors' openings; the main vents are wave-shaped slots, echoing the sea in the artwork.
    # A thin rounded frame runs round the whole lid.
    ART_H = OD - 2 * 8.0
    art = svg_art(HERE / "art" / "lobo_sol_familia.svg", 7.0, 8.0, ART_H)
    art_right = art.bounds[2]
    RCX = (NX0 + NX1) / 2                 # centre line of the right-hand column
    ld_holes = [rect(CH_X0 + 6, y - SLOT / 2, OW - T - 6, y + SLOT / 2) for y in frange(T + 9, T + CH_D - 6, 6)]
    ld_holes += grille(*MIC_XY, 6.5, hole_d=2.0, pitch=3.4) + grille(*BUZ_XY, 7.5, hole_d=2.4, pitch=4.0)
    ld_holes += [Point(HC_XY[0] + s * HC_PITCH / 2, HC_XY[1]).buffer(HC_HOLE / 2, quad_segs=24) for s in (-1, 1)]
    WAVE_X0, WAVE_X1 = art_right + 9, HC_XY[0] - HC_PITCH / 2 - HC_HOLE / 2 - 6
    ld_holes += [wave(WAVE_X0, WAVE_X1, y, 1.2, 12.0, 2.2) for y in frange(115.0, OD - 17, 6)]
    frame = rect(3.0, 3.0, OW - 3.0, OD - 3.0).buffer(-4).buffer(4).exterior.buffer(0.3)
    ld_eng = [art, frame,
              qr_code(RCX, 70.0, 1.0), text(QR_TEXT, RCX, 64.5, 2.6),
              wave(NX0 + 4, NX1 - 4, 59.0, 0.9, 10.0, 0.5),
              text("CONTROL AMBIENTAL", (WAVE_X0 + WAVE_X1) / 2, 107.0, 3.2),
              text("MICRÓFONO", MIC_XY[0], MIC_XY[1] - 11, 2.8), text("ALARMA", BUZ_XY[0], BUZ_XY[1] - 12, 3.0),
              text("TEMP. / HUMEDAD", CH_X0 + CH_W / 2, T + CH_D + 5, 2.8)] + NOTICE
    if art_right > NX0 - 3:
        raise SystemExit(f"FAIL lid: the artwork ({art_right:.1f}) runs into the notice ({NX0:.1f})")
    add_panel("lid", rect(0, 0, OW, OD), ld_holes, ld_eng, (0, 0, OH), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, 2.2), group="lid")

c, lw = LIP_CLR, LIP_W
strips = {
    "strip back": rect(T + c, OD - T - c - lw, WB_X0 - c, OD - T - c),
    "strip front": rect(T + c, T + c, OW - T - c, T + c + lw),
    "strip left": rect(T + c, T + c + lw, T + c + lw, OD - T - c - lw),
    "strip right": rect(OW - T - c - lw, T + c + lw, OW - T - c, WA_Y0 - c),
} if MESA else {}
for name, s in strips.items():
    add_panel(name, s, [], [], (0, 0, OH - T), (1, 0, 0), (0, 1, 0), (0, 0, 1), T, (0, 0, 2.2), group="lid")
for name, (ax, f, u0, u1) in SKIRTS.items():
    if ax == "x":
        add_panel(name, skirt_local(u0, u1), [], [], (0, f, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0), 0, (0, 0, 2.2),
                  group="lid")
    else:
        add_panel(name, skirt_local(u0, u1), [], [], (f, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), 0, (0, 0, 2.2),
                  group="lid")

tp = segs(0, 40)
test_p = unary_union([rect(0, T, 40, 20)] + [rect(a0, 0, a1, T) for a0, a1, i in tp if i % 2])
test_q = rect(0, 0, 40, 20).difference(unary_union([rect(a0, 20 - T, a1, 20) for a0, a1, i in tp if i % 2]))
tests = [("test P", test_p, [text("PRUEBA DE AJUSTE", 20, 12, 2.6)]), ("test Q", test_q, [text("CORTAR PRIMERO", 20, 8, 2.6)])]

# ---------- sheet layout ----------
by_name = {p["name"]: p for p in panels}
items = {n: (by_name[n]["shape"], by_name[n]["engrave"]) for n in by_name}
for n, s, e in tests:
    items[n] = (s, unary_union(e).intersection(s))
def footprint(n, rot):
    s = items[n][0]
    if rot:
        s = affinity.rotate(s, 90, origin=(0, 0))
    x0, y0, x1, y1 = s.bounds
    return x1 - x0, y1 - y0


placements = []  # (name, x, y, rotated): top-left corner on the sheet
if MESA:
    ROT = {"strip right"}  # lay it flat in the last row
    rows = [["floor", "lid", "strip left"], ["front", "back"], ["left", "right"],
            ["wall B", "wall A", "test P", "test Q"], ["strip back", "strip front", "strip right"]]
    y = MARGIN
    for row in rows:
        x, row_h = MARGIN, 0.0
        for n in row:
            w, h = footprint(n, n in ROT)
            placements.append((n, x, y, n in ROT))
            x += w + GAP
            row_h = max(row_h, h)
        y += row_h + GAP
else:
    # The bigger pared box only fits in columns: floor, lid and the inner walls on the left; front,
    # back and the sides standing on end in the middle; the narrow pieces down the right-hand edge.
    def column(names, x, y, rot):
        """Stack pieces downward; rot=None stands each piece on end (long side vertical)."""
        for n in names:
            r = footprint(n, False)[0] > footprint(n, False)[1] if rot is None else rot
            placements.append((n, x, y, r))
            y += footprint(n, r)[1] + GAP
        return y

    y = column(["floor", "lid"], MARGIN, MARGIN, False)
    placements.append(("wall P", MARGIN, y, False))
    placements.append(("wall B", MARGIN + footprint("wall P", False)[0] + GAP, y, False))
    xm = MARGIN + footprint("floor", False)[0] + GAP
    xm2 = xm + footprint("front", True)[0] + GAP
    column(["front", "left"], xm, MARGIN, True)
    column(["back", "right"], xm2, MARGIN, True)
    xn = xm2 + footprint("back", True)[0] + GAP
    y = column(["wall A"], xn, MARGIN, False)
    y = column(["test P", "test Q"], xn, y, None)
    sw = SKIRT_H + T
    column(["skirt left", "skirt right"], xn, y, None)
    column(["skirt front"], xn + sw + GAP, y, None)

missing = set(items) - {n for n, *_ in placements}
if missing:
    raise SystemExit(f"FAIL layout: not placed on the sheet: {sorted(missing)}")

placed_cut, placed_eng, boxes = [], [], []
for n, x, y, rot in placements:
    s, e = items[n]
    if rot:
        s, e = (affinity.rotate(g, 90, origin=(0, 0)) for g in (s, e))
    x0, y0, x1, y1 = s.bounds
    w, h = x1 - x0, y1 - y0

    def place(g):
        g = affinity.translate(g, -x0, -y0)
        g = affinity.scale(g, 1, -1, origin=(0, h / 2))
        return affinity.translate(g, x, y)
    placed_cut.append(place(s).buffer(KERF / 2, join_style=2))
    placed_eng.append(place(e) if not e.is_empty else Polygon())
    boxes.append((n, x, y, w, h))

for n, x, y0, w, h in boxes:
    if x + w > SHEET - MARGIN + 1e-6 or y0 + h > SHEET - MARGIN + 1e-6:
        raise SystemExit(f"FAIL layout: {n} runs off the {SHEET:.0f} mm sheet ({x + w:.1f}, {y0 + h:.1f})")
for i in range(len(placed_cut)):
    for j in range(i + 1, len(placed_cut)):
        if placed_cut[i].buffer(0.5).intersects(placed_cut[j]):
            raise SystemExit(f"FAIL layout: {boxes[i][0]} touches {boxes[j][0]}")


def d_ring(coords):
    pts = list(coords)[:-1]
    return "M" + " L".join(f"{x:.3f} {y:.3f}" for x, y in pts) + " Z"


def d_poly(geom):
    out = []
    for poly in getattr(geom, "geoms", [geom]):
        if poly.is_empty:
            continue
        out.append(d_ring(poly.exterior.coords))
        out += [d_ring(r.coords) for r in poly.interiors]
    return " ".join(out)


cut_inner = " ".join(d_ring(r.coords) for g in placed_cut for p in getattr(g, "geoms", [g]) for r in p.interiors)
cut_outer = " ".join(d_ring(p.exterior.coords) for g in placed_cut for p in getattr(g, "geoms", [g]))
eng_d = " ".join(d_poly(e) for e in placed_eng if not e.is_empty)

svg = f'''<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" xmlns:inkscape="http://www.inkscape.org/namespaces/inkscape"
     width="{SHEET:.0f}mm" height="{SHEET:.0f}mm" viewBox="0 0 {SHEET:.0f} {SHEET:.0f}">
  <title>La Brisa box ({VARIANT}) v{VERSION} - 3 mm MDF, {SHEET:.0f} x {SHEET:.0f} mm. Black fill = engrave, red line = cut</title>
  <g id="engrave" inkscape:groupmode="layer" inkscape:label="Engrave">
    <path fill="#000000" stroke="none" fill-rule="evenodd" d="{eng_d}"/>
  </g>
  <g id="cut" inkscape:groupmode="layer" inkscape:label="Cut">
    <path fill="none" stroke="#FF0000" stroke-width="0.1" d="{cut_inner}"/>
    <path fill="none" stroke="#FF0000" stroke-width="0.1" d="{cut_outer}"/>
  </g>
</svg>
'''
(HERE / f"box-cut{SUFFIX}-v{VERSION}.svg").write_text(svg)


# ---------- 3D model data ----------
def poly_json(geom):
    out = []
    for p in getattr(geom, "geoms", [geom]):
        if p.is_empty or p.geom_type != "Polygon":
            continue
        out.append({"outer": [[round(x, 3), round(y, 3)] for x, y in list(p.exterior.coords)[:-1]],
                    "holes": [[[round(x, 3), round(y, 3)] for x, y in list(r.coords)[:-1]] for r in p.interiors]})
    return out


def bx(name, x0, y0, z0, w, d, h, color, group="parts"):
    return {"type": "box", "name": name, "min": [x0, y0, z0], "size": [w, d, h], "color": color, "group": group}


def cyl(name, center, axis, r, length, color, group="parts"):
    return {"type": "cyl", "name": name, "center": center, "axis": axis, "r": r, "len": length,
            "color": color, "group": group}


if MESA:
    zb = T + STANDOFF
    dk_y1 = py + pd - 6                       # DevKit USB end, toward the back wall
    parts = [bx("Placa principal", px, py, zb, pw, pd, 1.6, "#8a5a2b"),
             bx("Zócalo ESP32", ESP_USB_X - 12.7 - 1.25, dk_y1 - 51, zb + 1.6, 2.5, 48, 8.5, "#1b1b1b"),
             bx("Zócalo ESP32", ESP_USB_X + 12.7 - 1.25, dk_y1 - 51, zb + 1.6, 2.5, 48, 8.5, "#1b1b1b"),
             bx("ESP32 DevKit", ESP_USB_X - 14, dk_y1 - 55, zb + 10.1, 28, 55, 1.6, "#202326"),
             bx("Módulo ESP32", ESP_USB_X - 9, dk_y1 - 55, zb + 11.7, 18, 25, 3.2, "#b8bcc2"),
             bx("Conector USB-C", ESP_USB_X - 4.5, dk_y1 - 6, zb + 11.7, 9, 7, 3.2, "#9ea3a8")]
    parts += [bx("Conector JST", px + 40 + k * 12, py + 44, zb + 1.6, 10, 6, 7, "#f0efe8") for k in range(5)]
    parts.append(bx("Bornera 5V", J7_X - 5, py + pd - 12, zb + 1.6, 10.2, 8, 10, "#2f7a4a"))
    for x, label, part in MQ:
        can_len = 17.0
        parts.append(cyl(f"{part} ({label})", [x, T, MQ_Z], [0, 1, 0], 9.5, can_len, "#a4a9ad"))
        parts.append(bx(f"Módulo {part}", x - 16, T + can_len, MQ_Z - 11, 32, 1.6, 22, "#1d4f91"))
    parts.append(bx("DHT22", CH_X0, CH_Y0 + 16, T + 6, 7.7, 15, 25, "#f3f3ee"))
    parts.append(bx("Micrófono INMP441", MIC_XY[0] - 7, MIC_XY[1] - 7, OH - 1.6, 14, 14, 1.6, "#5b3fa0", group="lid"))
    parts.append(cyl("Zumbador de alarma", [BUZ_XY[0], BUZ_XY[1], OH - 9], [0, 0, 1], 6, 9, "#1e1f21", group="lid"))
    parts.append(bx("Cable USB-C", ESP_USB_X - 6, OD - 6, USB_Z - 3.5, 12, 32, 7, "#2a2c2e"))
else:
    zb = T + STANDOFF
    esp_x0 = ESP_USB_X - 14
    parts = [bx("Placa principal", px, py, zb, pw, pd, 1.6, "#8a5a2b"),
             bx("Zócalo ESP32", ESP_USB_X - 12.7 - 1.25, py + 9, zb + 1.6, 2.5, 48, 8.5, "#1b1b1b"),
             bx("Zócalo ESP32", ESP_USB_X + 12.7 - 1.25, py + 9, zb + 1.6, 2.5, 48, 8.5, "#1b1b1b"),
             bx("ESP32 DevKit", esp_x0, py + 6, zb + 10.1, 28, 55, 1.6, "#202326"),
             bx("Módulo ESP32", esp_x0 + 5, py + 6 + 30, zb + 11.7, 18, 25, 3.2, "#b8bcc2"),
             bx("Conector USB-C", ESP_USB_X - 4.5, py + 5, zb + 11.7, 9, 7, 3.2, "#9ea3a8")]
    parts += [bx("Conector JST", px + 8 + k * 13, py + 40, zb + 1.6, 10, 6, 7, "#f0efe8") for k in range(5)]
    parts.append(bx("Bornera 5V", px + 16, py + 4, zb + 1.6, 10.2, 8, 10, "#2f7a4a"))
    for x, label, part in MQ:
        can_len = 17.0
        parts.append(cyl(f"{part} ({label})", [x, OD - T - can_len, MQ_Z], [0, 1, 0], 9.5, can_len, "#a4a9ad"))
        parts.append(bx(f"Módulo {part}", x - 16, OD - T - can_len - 1.6, MQ_Z - 11, 32, 1.6, 22, "#1d4f91"))
    parts.append(bx("DHT22", CH_X0, T + 12, T + 6, 7.7, 15, 25, "#f3f3ee"))
    parts.append(bx("Micrófono INMP441", MIC_XY[0] - 7, MIC_XY[1] - 7, OH - 1.6, 14, 14, 1.6, "#5b3fa0", group="lid"))
    parts.append(cyl("Zumbador de alarma", [BUZ_XY[0], BUZ_XY[1], OH - 9], [0, 0, 1], 6, 9, "#1e1f21", group="lid"))
    # HC-SR04 behind the lid, transducers flush with its outside face
    hb_z = OH - HC_CAN - 1.6
    parts.append(bx("Sensor de proximidad HC-SR04", HC_XY[0] - HC_W / 2, HC_XY[1] - HC_D / 2, hb_z, HC_W, HC_D, 1.6,
                    "#1d4f91", group="lid"))
    for s in (-1, 1):
        parts.append(cyl("Transductor HC-SR04", [HC_XY[0] + s * HC_PITCH / 2, HC_XY[1], hb_z + 1.6], [0, 0, 1], 8.0,
                         HC_CAN + T, "#b8bcc2", group="lid"))
    # 220 V compartment: outlet box, charger, straight USB-A plug, the cut cable to J7, mains cord
    oz0 = T + 1
    parts.append(bx("Caja con toma 220 V", T + 1, T, oz0, OUTLET_W, OUTLET_D, OUTLET_H, "#efeee8"))
    ccx, ccz = T + 1 + OUTLET_W / 2, oz0 + OUTLET_H / 2
    parts.append(bx("Cargador de celular", ccx - CHARGER_W / 2, T + OUTLET_D, ccz - CHARGER_H / 2,
                    CHARGER_W, CHARGER_L, CHARGER_H, "#25272a"))
    plug_y0 = T + OUTLET_D + CHARGER_L
    parts.append(bx("Ficha USB-A", ccx - 8, plug_y0, ccz - 4, 16, T + POWER_RUN - plug_y0, 8, "#1b1c1e"))
    cy_h, cz_h = CABLE_HOLE[0], CABLE_HOLE[1]
    parts.append(bx("Cable USB (5V y GND)", ccx - 2, T + POWER_RUN, cz_h - 2, 4, cy_h - T - POWER_RUN + 2, 4, "#2a2c2e"))
    parts.append(bx("Cable USB (5V y GND)", ccx - 2, cy_h - 2, cz_h - 2, XO + 4 - ccx + 2, 4, 4, "#2a2c2e"))
    parts.append(bx("Cable USB (5V y GND)", XO, py + 6, T, 4, cy_h + 2 - py - 6, 4, "#2a2c2e"))
    parts.append(bx("Cable USB (5V y GND)", XO, py + 6, T, px + 21 - XO, 4, 4, "#2a2c2e"))
    parts.append(cyl("Cable de 220 V", [CORD_HOLE[0], -60, CORD_HOLE[1]], [0, 1, 0], 3.5, 60 + T, "#f4f4f0"))


# The skirt hangs inside the box: it must clear every part, in the box or on the lid
for name, (ax, f, u0, u1) in SKIRTS.items():
    sk = (u0, f, OH - SKIRT_H, u1, f + T, OH) if ax == "x" else (f, u0, OH - SKIRT_H, f + T, u1, OH)
    for q in parts:
        if q["type"] == "box":
            lo, hi = q["min"], [m + d for m, d in zip(q["min"], q["size"])]
        else:
            end = [c + a * q["len"] for c, a in zip(q["center"], q["axis"])]
            lo = [min(a, b) - q["r"] for a, b in zip(q["center"], end)]
            hi = [max(a, b) + q["r"] for a, b in zip(q["center"], end)]
        if all(lo[k] < sk[k + 3] and hi[k] > sk[k] for k in range(3)):
            raise SystemExit(f"FAIL {name}: runs into {q['name']}")


model = {
    "version": VERSION, "variant": VARIANT, "T": T, "kerf": KERF, "outer": [OW, OD, OH + T], "inner": [IW, ID, IH],
    "sheet": {"size": SHEET, "cut": cut_inner + " " + cut_outer, "engrave": eng_d,
              "pieces": [{"name": n, "x": round(x, 2), "y": round(y, 2), "w": round(w, 2), "h": round(h, 2)}
                         for n, x, y, w, h in boxes]},
    "panels": [{"name": p["name"], "label": LABELS.get(p["name"], p["name"]), "group": p["group"], "shape": poly_json(p["shape"]),
                "engrave": poly_json(p["engrave"]), "origin": p["origin"], "A": p["A"], "B": p["B"],
                "N": p["N"], "ew": p["ew"], "explode": p["explode"]} for p in panels],
    "parts": parts,
}
(HERE / f"box-model{SUFFIX}-v{VERSION}.json").write_text(json.dumps(model, separators=(",", ":")))

print(f"box {VARIANT} v{VERSION}: outside {OW:.0f} x {OD:.0f} x {OH + T:.0f} mm (with lid), inside {IW:.0f} x {ID:.0f} x {IH:.0f}")
print(f"{len(boxes)} pieces, sheet height used {max(y + h for _, _, y, _, h in boxes):.1f} mm of {SHEET:.0f}")
if MESA:
    print(f"USB-C opening: x {ESP_USB_X - USB_W / 2:.1f}-{ESP_USB_X + USB_W / 2:.1f}, z {USB_Z - USB_H / 2:.1f}-{USB_Z + USB_H / 2:.1f}")
print("ALL CHECKS OK")
