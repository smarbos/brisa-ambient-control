#!/usr/bin/env python3
"""La Brisa ambient-control enclosure: finger-jointed 3 mm MDF box, laser cut from one 400 x 400 mm sheet.

Two variants:
  python3 generate_box.py          wall-mounted ("pared")
  python3 generate_box.py mesa     table-top ("mesa")

Writes (mesa files carry "-mesa" in the name):
  box-cut[-mesa]-v<VERSION>.svg    laser file, layer "Engrave" (black fill) + layer "Cut" (red hairline)
  box-model[-mesa]-v<VERSION>.json panel geometry + parts, used by the 3D preview

Pared: the floor goes against the wall (keyholes), the lid faces the room. "Back" wall = top edge
when hung (MQ gas sensors, heat out), "front" wall = bottom edge (USB-C, DHT22 chamber air inlet).
Mesa: the floor sits on the table, the lid is on top. Front wall faces the people in the room (MQ
grilles, heat out through the lid), back wall takes the cables (USB-C, 5V) and the DHT22 chamber
sits in the back-right corner, away from the MQ heaters.

World axes (mm): x = left->right, y = front->back, z = floor->lid. Origin = outer front-left-floor
corner. Each panel is described in "view" coordinates (a right, b up) as seen from the face that gets
engraved (outside for walls and lid, inside for the floor), so text reads correctly on the sheet.
"""
import json
import math
import sys
from pathlib import Path

from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely import affinity
from shapely.geometry import Point, Polygon
from shapely.geometry import box as rect
from shapely.ops import unary_union

HERE = Path(__file__).resolve().parent
VERSION = "1.0"
VARIANT = sys.argv[1] if len(sys.argv) > 1 else "pared"
if VARIANT not in ("pared", "mesa"):
    raise SystemExit("usage: generate_box.py [pared|mesa]")
MESA = VARIANT == "mesa"
SUFFIX = "-mesa" if MESA else ""

T = 3.0            # MDF thickness. Measure your sheet; 3 mm MDF is often 2.8-3.2 mm.
KERF = 0.12        # beam width. Cut path is offset KERF/2 outward, so joints come out tight.
FINGER = 10.0
IW, ID, IH = 150.0, 135.0, 42.0
OW, OD, OH = IW + 2 * T, ID + 2 * T, IH + T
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
PCB = (T + 3, OD - T - 3 - 90.0, 100.0, 90.0) if MESA else (T + 3, T + 3, 100.0, 90.0)
DESIGN_X0 = PCB[0] + 2.0                 # where the 96 x 60 etched design starts on the blank (x)
STANDOFF = 6.0
_ESP_DX = 2.0 + 67.5 + 25.4 / 2          # DevKit centre from the blank's edge, from pcb/generate_pcb.py
ESP_USB_X = PCB[0] + PCB[2] - _ESP_DX if MESA else DESIGN_X0 + 67.5 + 25.4 / 2
USB_Z = T + STANDOFF + 1.6 + 8.5 + 1.6 + 1.6   # floor + standoff + board + socket + DevKit + half plug
USB_W, USB_H = 20.0, 12.0
J7_Y = T + 14.0                          # pared: 5V screw terminal, near the front-left of the board
J7_X = PCB[0] + PCB[2] - 2.0 - 22.5      # mesa: same terminal after the 180 degree turn

MQ = [(T + 32.0, "CO", "MQ-7"), (T + 80.0, "HUMO", "MQ-2")]  # world x, label, part
MQ_Z = T + IH / 2
if MESA:
    MIC_XY = (OW - T - 20, T + 62)
    BUZ_XY = (OW - T - 20, T + 30)
else:
    MIC_XY = (OW - T - 20, T + 108)
    BUZ_XY = (OW - T - 20, T + 78)
KEYHOLES = [(T + 30, T + 108), (OW - T - 22, T + 60)]
LIP_W, LIP_CLR = 8.0, 0.4
SLOT = 2.5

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


def add_panel(name, shape, holes, engrave, origin, A, B, N, ew, explode, group="box", notch=()):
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
NX0, NX1, NY0, NY1 = (6.0, 110.0, 44.0, 85.0) if MESA else (6.0, 110.0, 12.0, 53.0)
NOTICE = [ring(NX0, NY0, NX1, NY1, 0.3), text("AVISO", (NX0 + NX1) / 2, NY1 - 6, 4.2)]
NOTICE += [text_line(s, (NX0 + NX1) / 2, NY1 - 16 - k * 6.2, 3.0) for k, s in enumerate(NOTICE_LINES)]
for g in NOTICE[2:]:
    if g.bounds[0] < NX0 + 2 or g.bounds[2] > NX1 - 2:
        raise SystemExit(f"FAIL notice: a line is wider than its frame ({g.bounds[0]:.1f}-{g.bounds[2]:.1f})")

LABELS = {"front": "Frente" if MESA else "Lateral inferior", "back": "Trasera" if MESA else "Lateral superior",
          "left": "Lateral izquierdo", "right": "Lateral derecho",
          "floor": "Base (sobre la mesa)" if MESA else "Fondo (contra la pared)", "lid": "Tapa",
          "wall B": "Pared de la cámara B", "wall A": "Pared de la cámara A",
          "strip back": "Listón de la tapa", "strip front": "Listón de la tapa",
          "strip left": "Listón de la tapa", "strip right": "Listón de la tapa"}

if MESA:
    # Front = faces the room (seen from outside: a = x, b = z): MQ grilles
    fr_holes, fr_eng = [], []
    for x, label, _ in MQ:
        fr_holes += grille(x, MQ_Z, 10.0)
        fr_eng.append(text(label, x, MQ_Z + 15.5, 3.4))
    fr_eng.append(text("LA BRISA", (OW - T + 106) / 2 + 2, MQ_Z + 2, 5.0))
    fr_eng.append(text("CONTROL AMBIENTAL", (OW - T + 106) / 2 + 2, MQ_Z - 5, 2.4))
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

    # Lid = on top, read from the front (seen from above: a = x, b = y)
    ld_holes = [rect(CH_X0 + 6, y - SLOT / 2, OW - T - 6, y + SLOT / 2) for y in frange(CH_Y0 + 6, OD - T - 9, 6)]
    ld_holes += vslots(frange(T + 14, T + 98, 6), T + 13, T + 31)      # MQ heat out, above the cans
    ld_holes += grille(*MIC_XY, 6.5, hole_d=2.0, pitch=3.4) + grille(*BUZ_XY, 7.5, hole_d=2.4, pitch=4.0)
    ld_eng = [text("LA BRISA", 58, OD - 22, 11.0), text("CONTROL AMBIENTAL", 58, OD - 34, 3.4),
              text("SALIDA DE CALOR", T + 56, T + 37, 2.8),
              text("MICRÓFONO", MIC_XY[0], MIC_XY[1] - 11, 2.8), text("ALARMA", BUZ_XY[0], BUZ_XY[1] - 12, 3.0),
              text("TEMP. / HUMEDAD", CH_X0 + CH_W / 2, WA_Y0 - 5, 2.8)] + NOTICE
    add_panel("lid", rect(0, 0, OW, OD), ld_holes, ld_eng, (0, 0, OH), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, 2.2), group="lid")

else:
    # Front = bottom edge when hung (seen from outside: a = x, b = z)
    fr_holes = [rect(ESP_USB_X - USB_W / 2, USB_Z - USB_H / 2, ESP_USB_X + USB_W / 2, USB_Z + USB_H / 2)]
    fr_holes += vslots(frange(CH_X0 + 7, OW - T - 6, 6), T + 5, T + 22)
    fr_eng = [text("USB-C", ESP_USB_X, USB_Z + USB_H / 2 + 5, 3.2),
              text("ENTRADA DE AIRE", CH_X0 + CH_W / 2, T + 27, 2.4)]
    add_panel("front", front_back_local(), fr_holes, fr_eng, (0, 0, 0), (1, 0, 0), (0, 0, 1), (0, 1, 0),
              0, (0, -1, 0))

    # Back = top edge when hung (seen from outside: a = OW - x): MQ grilles + heat vents
    bk_holes, bk_eng = [], []
    for x, label, _ in MQ:
        bk_holes += grille(OW - x, MQ_Z, 10.0)
        bk_eng.append(text(label, OW - x, MQ_Z + 15.5, 3.4))
    bk_holes += vslots([OW - x for x in frange(T + 106, OW - T - 10, 6)], T + 8, OH - 9)
    bk_eng.append(text("SALIDA DE CALOR", OW - (T + 106 + OW - T - 10) / 2, OH - 4.5, 2.8))
    add_panel("back", front_back_local(), bk_holes, bk_eng, (OW, OD - T, 0), (-1, 0, 0), (0, 0, 1),
              (0, 1, 0), T, (0, 1, 0))

    # Left (seen from outside: a = OD - y): notch for the optional 5V screw-terminal cable
    lf_shape = affinity.scale(side_local(), -1, 1, origin=(OD / 2, 0))
    lf_notch = [rect(OD - J7_Y - 6, OH - 10, OD - J7_Y + 6, OH + 1)]
    lf_eng = [text("ENTRADA 5V", OD - J7_Y, OH - 15, 3.2)]
    add_panel("left", lf_shape, [], lf_eng, (0, OD, 0), (0, -1, 0), (0, 0, 1), (1, 0, 0), 0,
              (-1, 0, 0), notch=lf_notch)

    # Right (seen from outside: a = y): chamber inlets low
    rt_holes = vslots(frange(T + 8, T + CH_D - 5, 6), T + 5, T + 22)
    rt_eng = [text("ENTRADA DE AIRE", T + CH_D / 2, T + 27, 2.8)]
    add_panel("right", side_local(), rt_holes, rt_eng, (OW - T, 0, 0), (0, 1, 0), (0, 0, 1), (1, 0, 0), T,
              (1, 0, 0))

    # Chamber walls, two tabs each into the floor; wall B has a notch on the lid edge for the DHT cable

    # Floor = against the wall (seen from inside: a = x, b = y)
    bt_holes = CH_SLOTS + [keyhole(x, y) for x, y in KEYHOLES]
    bt_eng = [ring(px, py, px + pw, py + pd), text("PLACA PRINCIPAL 100 x 90", px + pw / 2, py + pd / 2 + 5, 4.0),
              text("lado USB-C del ESP32 hacia este borde", px + pw / 2, py + 6, 2.4),
              text("perforar M3 usando los agujeros de la placa", px + pw / 2, py + pd / 2 - 2, 2.4),
              arrow_up(OW / 2 - 6, OD - T - 16), text("ARRIBA", OW / 2 + 15, OD - T - 15, 4.0),
              text("DHT22", CH_X0 + CH_W / 2, T + CH_D / 2, 3.4)]
    add_panel("floor", bottom_local(), bt_holes, bt_eng, (0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, -1))

    # Lid = faces the room (seen from outside: a = x, b = y)
    ld_holes = [rect(CH_X0 + 6, y - SLOT / 2, OW - T - 6, y + SLOT / 2) for y in frange(T + 9, T + CH_D - 6, 6)]
    ld_holes += grille(*MIC_XY, 6.5, hole_d=2.0, pitch=3.4) + grille(*BUZ_XY, 7.5, hole_d=2.4, pitch=4.0)
    ld_eng = [text("LA BRISA", 62, 82, 11.0), text("CONTROL AMBIENTAL", 62, 70, 3.4),
              text("MICRÓFONO", MIC_XY[0], MIC_XY[1] - 11, 2.8), text("ALARMA", BUZ_XY[0], BUZ_XY[1] - 12, 3.0),
              text("TEMP. / HUMEDAD", CH_X0 + CH_W / 2, T + CH_D + 5, 2.8)] + NOTICE
    add_panel("lid", rect(0, 0, OW, OD), ld_holes, ld_eng, (0, 0, OH), (1, 0, 0), (0, 1, 0), (0, 0, 1), T,
              (0, 0, 2.2), group="lid")

c, lw = LIP_CLR, LIP_W
strips = {
    "strip back": rect(T + c, OD - T - c - lw, WB_X0 - c, OD - T - c),
    "strip front": rect(T + c, T + c, OW - T - c, T + c + lw),
    "strip left": rect(T + c, T + c + lw, T + c + lw, OD - T - c - lw),
    "strip right": rect(OW - T - c - lw, T + c + lw, OW - T - c, WA_Y0 - c),
} if MESA else {
    "strip back": rect(T + c, OD - T - c - lw, OW - T - c, OD - T - c),
    "strip front": rect(T + c, T + c, WB_X0 - c, T + c + lw),
    "strip left": rect(T + c, T + c + lw, T + c + lw, OD - T - c - lw),
    "strip right": rect(OW - T - c - lw, WA_Y0 + T + c, OW - T - c, OD - T - c - lw),
}
for name, s in strips.items():
    add_panel(name, s, [], [], (0, 0, OH - T), (1, 0, 0), (0, 1, 0), (0, 0, 1), T, (0, 0, 2.2), group="lid")

tp = segs(0, 40)
test_p = unary_union([rect(0, T, 40, 20)] + [rect(a0, 0, a1, T) for a0, a1, i in tp if i % 2])
test_q = rect(0, 0, 40, 20).difference(unary_union([rect(a0, 20 - T, a1, 20) for a0, a1, i in tp if i % 2]))
tests = [("test P", test_p, [text("PRUEBA DE AJUSTE", 20, 12, 2.6)]), ("test Q", test_q, [text("CORTAR PRIMERO", 20, 8, 2.6)])]

# ---------- sheet layout ----------
by_name = {p["name"]: p for p in panels}
items = {n: (by_name[n]["shape"], by_name[n]["engrave"]) for n in by_name}
for n, s, e in tests:
    items[n] = (s, unary_union(e).intersection(s))
ROT = {"strip right"}  # lay it flat in the last row
rows = [["floor", "lid", "strip left"], ["front", "back"], ["left", "right"],
        ["wall B", "wall A", "test P", "test Q"], ["strip back", "strip front", "strip right"]]

placed_cut, placed_eng, boxes = [], [], []
y = MARGIN
for row in rows:
    x, row_h = MARGIN, 0.0
    for n in row:
        s, e = items[n]
        if n in ROT:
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
        x += w + GAP
        row_h = max(row_h, h)
    y += row_h + GAP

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
    parts.append(bx("Cable USB-C", ESP_USB_X - 6, -26, USB_Z - 3.5, 12, 32, 7, "#2a2c2e"))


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
print(f"USB-C opening: x {ESP_USB_X - USB_W / 2:.1f}-{ESP_USB_X + USB_W / 2:.1f}, z {USB_Z - USB_H / 2:.1f}-{USB_Z + USB_H / 2:.1f}")
print("ALL CHECKS OK")
