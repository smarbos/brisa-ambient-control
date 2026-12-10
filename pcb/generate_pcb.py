#!/usr/bin/env python3
"""
Generates the ambient-control main board: single-sided, through-hole only, made by
laser-ablating paint off copper-clad pertinax (FR2) and etching it.

Outputs (next to this script), suffixed with VERSION:
  laser-copper-bottom-vX.svg          what the laser burns (black = burn), already mirrored
  laser-copper-bottom-vX-1200dpi.png  same, as a 1200 DPI raster for image-mode engraving
  assembly-top-vX.svg                 1:1 component-side placement guide, to print on paper

Requires shapely + matplotlib (text outlines), and rsvg-convert + ImageMagick for the PNG.
All coordinates are millimetres in the component-side (top) view, origin top-left, y down.

Layout in one paragraph: the ESP32 DevKit stands vertically on the right (antenna at the top
edge, USB-C toward the bottom edge). The module connectors are stacked on the left, each a
JST-XH header whose pins run left->right as 5V, 3V3, GND, SIG - so four vertical "lines" run
down the connector stack. 5V-powered modules (gas sensors, buzzer) get 4-pin headers, 3V3
ones 3-pin headers (pins 3V3/GND/SIG only), so a 5V plug can't go into a 3V3 socket; the
INMP441 I2S mic gets a 5-pin one (3V3, GND, then its three signals). Each connector's
signals run right to their J2 pins; the gas sensors pass through a 10k/20k divider (+1uF
filter) and the buzzer through a 1k series resistor, so nothing above 3.3V reaches a GPIO even
if a cable is plugged into the wrong socket. 3V3 leaves the stack at the top toward J2 pin 1,
through R6: with C3 at the bottom of the stack it forms an RC low-pass, so the 3V3 modules (the
mic above all) get a supply without the 50/100 Hz ripple a phone charger or a laptop's USB
carries - unfiltered, that ripple read as ~85 dB of hum on the INMP441. The MQ7/MQ2/BUZ
sockets' 3V3 pins are unused, so everything on the stack's 3V3 line can share the filter.
GND and 5V leave at the bottom toward J2 pins 14 and 19 (5V outermost), and the external 5V
input (terminal -> PTC fuse -> Schottky) sits in the corridor between those two bottom runs.
"""
import subprocess
from pathlib import Path

from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath
from shapely import affinity
from shapely.geometry import LineString, Point, Polygon, box
from shapely.ops import unary_union

OUT = Path(__file__).resolve().parent
VERSION = "1.5"

W, H = 96.0, 60.0
PITCH = 2.54
XH = 2.50            # JST-XH pin pitch

# Process rules, sized for a diode laser + ferric chloride rather than a PCB fab.
ISO = 0.6            # burned isolation channel around every non-GND copper shape
SIG_W = 0.8
RAIL_W = 1.2         # supply lines running through the connector stack
PWR_W = 1.5          # supply runs outside the stack
DRILL_DOT_R = 0.25   # burned dot at each pad centre: etches a pit that centres the drill bit
MIN_CLEARANCE = 0.4

# ---------------------------------------------------------------------------------------------
# ESP32 DevKitC 38-pin, vertical, in two 1x19 female headers. J2 (3V3 ... 5V) is the left row,
# pin 1 at the top (antenna end). MEASURE YOUR BOARD: some 38-pin clones use 24.13 mm instead
# of 25.4 mm between rows - only ESP_ROW_SPACING changes then.
ESP_ROW_SPACING = 25.4
ESP_J2_X = 67.5
ESP_J3_X = ESP_J2_X + ESP_ROW_SPACING
ESP_PIN1_Y = 4.0
J2 = ["3V3", "EN", "VP", "VN", "34", "35", "32", "33", "25", "26",
      "27", "14", "12", "GND", "13", "D2", "D3", "CMD", "5V"]
J3 = ["GND", "23", "22", "TX", "RX", "21", "GND", "19", "18", "5",
      "17", "16", "4", "0", "2", "15", "D1", "D0", "CLK"]
J2_NETS = {1: "3V3", 4: "CO", 5: "SMOKE", 6: "MIC_SD", 7: "MIC_SCK", 8: "MIC_WS", 9: "IO25",
           10: "BUZZ", 11: "DHT", 14: "GND", 19: "5V"}
J3_NETS = {1: "GND", 7: "GND"}


def esp_y(pin):
    return ESP_PIN1_Y + (pin - 1) * PITCH


# ---------------------------------------------------------------------------------------------
# Connector stack. Lines (x) shared by every connector:
X_5V, X_3V3, X_GND, X_SIG = 9.0, 9.0 + XH, 9.0 + 2 * XH, 9.0 + 3 * XH
# (copper label, supply, conditioning, signals as (net, J2 pin) from SIG rightward, y)
#   conditioning: None | "divider" (10k/20k + 1uF to GND) | "series" (1k)
# Stack order follows the J2 pin order of each socket's signals, so no two signal paths cross.
# The mic's three signals sit side by side (SIG and two more positions to its right) and
# peel off downward, so its row is followed by a taller gap.
CONNECTORS = [
    ("MQ7", "5V", "divider", [("CO", 4)], 9.0),
    ("MQ2", "5V", "divider", [("SMOKE", 5)], 15.5),
    ("MIC", "3V3", None, [("MIC_WS", 8), ("MIC_SCK", 7), ("MIC_SD", 6)], 22.0),
    ("IO25", "3V3", None, [("IO25", 9)], 31.0),
    ("BUZ", "5V", "series", [("BUZZ", 10)], 37.5),
    ("DHT", "3V3", None, [("DHT", 11)], 44.0),
]
FIRST_Y, LAST_Y = CONNECTORS[0][4], CONNECTORS[-1][4]
MIC_DROPS = [5.4, 2.9, 0.0]   # how far below the row each mic signal runs before turning right


FAN_END_X = 63.5           # signals finish their 45-degree fan-in here, then run flat into J2
R_TOP_X = 22.5             # first pad of every inline resistor
R_LEN = 10.16              # 1/4 W axial, lying flat
GND_RISER_X = 61.0
V5_RISER_X = 64.0
GND_BOTTOM_Y = 51.5
V5_BOTTOM_Y = 57.5
V3_TOP_Y = 2.75
R6_X = 30.0                # 3V3 filter resistor, lying flat in the top-edge 3V3 run
CORRIDOR_Y = (GND_BOTTOM_Y + V5_BOTTOM_Y) / 2      # external 5V input parts sit on this line
MOUNT_HOLES = [(3.5, 3.5), (3.5, H - 3.5), (W - 3.5, H - 3.5)]  # top-right is the antenna
MOUNT_PAD_R = 2.6
MOUNT_DRILL_R = 1.6

copper = []   # (net, shapely geometry)
pads = []     # (x, y, drill diameter)
parts = []    # assembly-drawing primitives, filled in as parts are placed


def trace(net, points, width):
    copper.append((net, LineString(points).buffer(width / 2, quad_segs=16)))


def pad(net, x, y, drill, w, h=None, square=False):
    """Round (h None), oval (w != h) or square pad of size w x h."""
    h = w if h is None else h
    if square:
        shape = box(x - w / 2, y - h / 2, x + w / 2, y + h / 2)
    elif abs(w - h) < 1e-9:
        shape = Point(x, y).buffer(w / 2, quad_segs=16)
    else:
        r = min(w, h) / 2
        dx, dy = max(0, w / 2 - r), max(0, h / 2 - r)
        shape = LineString([(x - dx, y - dy), (x + dx, y + dy)]).buffer(r, quad_segs=16)
    copper.append((net, shape))
    pads.append((x, y, drill))


def axial(ref, value, net_a, a, net_b, b, drill=0.8, pad_d=2.0, body=(6.3, 2.5), band=None):
    pad(net_a, *a, drill, pad_d)
    pad(net_b, *b, drill, pad_d)
    parts.append(("axial", ref, value, a, b, body, band))


def fan_route(net, start, pin):
    """Flat run from `start`, 45-degree fan-in ending at FAN_END_X, flat run into J2 `pin`."""
    sx, sy = start
    py = esp_y(pin)
    bend_x = FAN_END_X - abs(sy - py)
    pts = [start] if abs(bend_x - sx) < 1e-9 else [start, (bend_x, sy)]
    trace(net, pts + [(FAN_END_X, py), (ESP_J2_X, py)], SIG_W)


# --- ESP32 headers: ovals stretched across the row for a wider annular ring --------------------
for i in range(1, 20):
    pad(J2_NETS.get(i, f"NC_J2_{i}"), ESP_J2_X, esp_y(i), 1.0, 2.6, 1.7)
    pad(J3_NETS.get(i, f"NC_J3_{i}"), ESP_J3_X, esp_y(i), 1.0, 2.6, 1.7)

# --- Connector stack ---------------------------------------------------------------------------
def sig_xs(n):
    return [X_SIG + k * XH for k in range(n)]


for i, (label, supply, cond, signals, y) in enumerate(CONNECTORS):
    sxs = sig_xs(len(signals))
    # module side of the series/divider resistor, if there is one
    snets = [n + "_IN" if cond else n for n, _ in signals]
    xs = ([X_5V] if supply == "5V" else []) + [X_3V3, X_GND] + sxs
    nets = (["5V"] if supply == "5V" else []) + ["3V3_F", "GND"] + snets
    for x, n in zip(xs, nets):
        pad(n, x, y, 1.0, 1.7, 2.6)       # ovals stretched along y, away from the neighbours
    parts.append(("xh", f"J{i + 1}", label, xs, y, supply))

# Supply lines through the stack
first_5v = min(y for _, sup, _, _, y in CONNECTORS if sup == "5V")
trace("5V", [(X_5V, first_5v), (X_5V, V5_BOTTOM_Y)], RAIL_W)
trace("3V3_F", [(X_3V3, FIRST_Y), (X_3V3, LAST_Y)], RAIL_W)
trace("GND", [(X_GND, FIRST_Y), (X_GND, LAST_Y)], RAIL_W)

# 3V3: up out of the stack, along the top edge, through R6, into J2 pin 1. R6 + C3 (bottom of
# the stack) cut off at ~7 Hz: 50 Hz -17 dB, 100 Hz -23 dB. The modules on it draw ~3 mA (mic
# 1.4 mA, DHT22 up to 1.5 mA), so R6 drops ~0.15 V; keep IO25 to a few mA as well.
R6_A, R6_B = (R6_X, V3_TOP_Y), (R6_X + R_LEN, V3_TOP_Y)
trace("3V3_F", [(X_3V3, FIRST_Y), (X_3V3, V3_TOP_Y), R6_A], PWR_W)
axial("R6", "47Ω", "3V3_F", R6_A, "3V3", R6_B)
trace("3V3", [R6_B, (ESP_J2_X - 1.25, V3_TOP_Y), (ESP_J2_X, esp_y(1))], PWR_W)
# GND: down out of the stack, along the bottom, up into J2 pin 14
trace("GND", [(X_GND, LAST_Y), (X_GND, GND_BOTTOM_Y), (GND_RISER_X, GND_BOTTOM_Y),
              (GND_RISER_X, esp_y(14)), (ESP_J2_X, esp_y(14))], PWR_W)
# 5V: outermost - around everything at the bottom, up into J2 pin 19
trace("5V", [(X_5V, V5_BOTTOM_Y), (V5_RISER_X, V5_BOTTOM_Y), (V5_RISER_X, esp_y(19)),
             (ESP_J2_X, esp_y(19))], PWR_W)

# Signals
DIV = {"CO": dict(c_x=36.3, rb_x=40.0, side=-1), "SMOKE": dict(c_x=42.0, rb_x=46.0, side=+1)}
GND_BRANCH_Y = (CONNECTORS[0][4] + CONNECTORS[1][4]) / 2   # shared by both dividers, MQ7/MQ2
for label, supply, cond, signals, y in CONNECTORS:
    if cond is None and len(signals) > 1:
        for (net, pin), x, drop in zip(signals, sig_xs(len(signals)), MIC_DROPS):
            start = (x, y + drop)
            if drop:
                trace(net, [(x, y), start], SIG_W)
            fan_route(net, start, pin)
        continue
    net, pin = signals[0]
    if cond is None:
        fan_route(net, (X_SIG, y), pin)
    elif cond == "series":
        a, b = (R_TOP_X, y), (R_TOP_X + R_LEN, y)
        trace(net + "_IN", [(X_SIG, y), a], SIG_W)
        axial("R5", "1k", net + "_IN", a, net, b)
        fan_route(net, b, pin)
    else:  # 10k from the connector to the ADC node, 20k + 1uF from the node to GND
        d = DIV[net]
        a, node = (R_TOP_X, y), (R_TOP_X + R_LEN, y)
        rb_a, rb_b = (d["rb_x"], y), (d["rb_x"] + R_LEN, y)
        c_node, c_gnd = (d["c_x"], y), (d["c_x"], y - d["side"] * PITCH)
        trace(net + "_IN", [(X_SIG, y), a], SIG_W)
        idx = "12" if net == "CO" else "34"
        axial(f"R{idx[0]}", "10k", net + "_IN", a, net, node)
        trace(net, [node, rb_a], SIG_W)
        axial(f"R{idx[1]}", "20k", net, rb_a, "GND", rb_b)
        pad(net, *c_node, 0.8, 2.0)
        pad("GND", *c_gnd, 0.8, 2.0)
        parts.append(("ceramic", f"C{1 if net == 'CO' else 2}", "1µF", c_node, c_gnd))
        trace("GND", [rb_b, (rb_b[0], GND_BRANCH_Y)], PWR_W)
        # leave the node on the side away from the GND branch, then fan into J2
        out_y = y + d["side"] * 2.9
        trace(net, [node, (node[0], out_y)], SIG_W)
        fan_route(net, (node[0], out_y), pin)
trace("GND", [(X_GND, GND_BRANCH_Y), (DIV["SMOKE"]["rb_x"] + R_LEN, GND_BRANCH_Y)], PWR_W)

# 3V3 filter cap below the stack (the C of R6's RC): the 3V3 line runs on down past the last
# socket, GND sits beside it. 470µF in a 6.3 mm body exists at 6.3 V, plenty for 3.3 V.
C3_Y = 54.5
trace("3V3_F", [(X_3V3, LAST_Y), (X_3V3, C3_Y)], RAIL_W)
trace("GND", [(X_GND, GND_BOTTOM_Y), (X_GND, C3_Y)], PWR_W)
pad("3V3_F", X_3V3, C3_Y, 0.8, 1.8, square=True)
pad("GND", X_GND, C3_Y, 0.8, 1.8)
parts.append(("radial", "C3", "470µF", (X_3V3, C3_Y), (X_GND, C3_Y), 6.3, True))

# External 5V input in the bottom corridor: terminal -> PTC -> Schottky -> 5V run
T_GND_X = 20.0
t_gnd, t_in = (T_GND_X, CORRIDOR_Y), (T_GND_X + 5.08, CORRIDOR_Y)
pad("GND", *t_gnd, 1.3, 3.0)
pad("5V_IN", *t_in, 1.3, 3.0)
trace("GND", [t_gnd, (t_gnd[0], GND_BOTTOM_Y)], PWR_W)
parts.append(("terminal", f"J{len(CONNECTORS) + 1}", "5V IN", t_gnd, t_in))
f_a, f_b = (T_GND_X + 10.16, CORRIDOR_Y), (T_GND_X + 15.24, CORRIDOR_Y)
pad("5V_IN", *f_a, 1.0, 2.0)
pad("5V_FUSED", *f_b, 1.0, 2.0)
trace("5V_IN", [t_in, f_a], PWR_W)
parts.append(("ptc", "F1", "PTC 1.1A", f_a, f_b))
d_a, d_k = (T_GND_X + 20.0, CORRIDOR_Y), (T_GND_X + 32.7, CORRIDOR_Y)
axial("D1", "1N5822", "5V_FUSED", d_a, "5V", d_k, drill=1.4, pad_d=3.0, body=(9.5, 5.3), band="b")
trace("5V_FUSED", [f_b, d_a], PWR_W)
trace("5V", [d_k, (d_k[0], V5_BOTTOM_Y)], PWR_W)
# 5V bulk cap straddling the corridor
C5_X = 57.5
pad("GND", C5_X, CORRIDOR_Y - 1.5, 0.8, 1.8)
pad("5V", C5_X, CORRIDOR_Y + 2.0, 0.8, 1.8, square=True)
trace("GND", [(C5_X, CORRIDOR_Y - 1.5), (C5_X, GND_BOTTOM_Y)], PWR_W)
trace("5V", [(C5_X, CORRIDOR_Y + 2.0), (C5_X, V5_BOTTOM_Y)], PWR_W)
parts.append(("radial", "C4", "470µF", (C5_X, CORRIDOR_Y + 2.0), (C5_X, CORRIDOR_Y - 1.5), 8.0, True))

for mx, my in MOUNT_HOLES:
    copper.append(("GND", Point(mx, my).buffer(MOUNT_PAD_R, quad_segs=16)))

# No copper under the WROOM antenna end of the module.
ANTENNA_KEEPOUT = box(ESP_J2_X - 1.25, 0, W, ESP_PIN1_Y + 1.3)

# --- Copper-side text (placed in copper-side, i.e. mirrored, coordinates) ----------------------
FONT = FontProperties(family="DejaVu Sans", weight="bold")


def text_shape(s, cx, cy, size):
    tp = TextPath((0, 0), s, size=size, prop=FONT)
    shape = Polygon()
    for ring in tp.to_polygons():
        if len(ring) >= 3:
            shape = shape.symmetric_difference(Polygon(ring).buffer(0))
    shape = affinity.scale(shape, 1, -1, origin=(0, 0))
    minx, miny, maxx, maxy = shape.bounds
    return affinity.translate(shape, cx - (minx + maxx) / 2, cy - (miny + maxy) / 2)


def mirror_x(x):
    return W - x


copper_text = [text_shape(label, mirror_x(3.7), y, 1.5) for label, *_, y in CONNECTORS]
mid_x = (ESP_J2_X + ESP_J3_X) / 2
copper_text += [text_shape(s, mirror_x(mid_x), y, 2.4)
                for s, y in [("AMBIENT", 24.0), ("CONTROL", 27.8), (f"v{VERSION}", 31.6)]]
copper_text = unary_union(copper_text)


def build():
    all_copper = unary_union([g for _, g in copper])
    non_gnd = unary_union([g for n, g in copper if n != "GND"])
    burn = unary_union([non_gnd.buffer(ISO, quad_segs=16), ANTENNA_KEEPOUT]).difference(all_copper)
    dots = unary_union([Point(x, y).buffer(DRILL_DOT_R, quad_segs=12) for x, y, _ in pads] +
                       [Point(x, y).buffer(DRILL_DOT_R, quad_segs=12) for x, y in MOUNT_HOLES])
    mount_rings = unary_union([Point(x, y).buffer(MOUNT_DRILL_R + 0.12, quad_segs=24)
                               .difference(Point(x, y).buffer(MOUNT_DRILL_R - 0.12, quad_segs=24))
                               for x, y in MOUNT_HOLES])
    outline = box(0, 0, W, H).difference(box(0.3, 0.3, W - 0.3, H - 0.3))
    burn_top = unary_union([burn, dots, mount_rings, outline])
    burn_bottom = unary_union([affinity.scale(burn_top, -1, 1, origin=(W / 2, 0)), copper_text])
    return all_copper, burn_bottom


def drc():
    nets = {}
    for n, g in copper:
        nets.setdefault(n, []).append(g)
    merged = {n: unary_union(gs) for n, gs in nets.items()}
    names = sorted(merged)
    worst = (99.0, None, None)
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            d = merged[a].distance(merged[b])
            if d < worst[0]:
                worst = (d, a, b)
    mirrored = affinity.scale(unary_union([g for _, g in copper]), -1, 1, origin=(W / 2, 0))
    text_gap = copper_text.distance(mirrored)
    edge_gap = min(g.distance(box(0, 0, W, H).exterior) for n, g in copper
                   if not any(g.equals(Point(x, y).buffer(MOUNT_PAD_R, quad_segs=16))
                              for x, y in MOUNT_HOLES))
    print(f"min clearance between nets: {worst[0]:.2f} mm ({worst[1]} <-> {worst[2]})")
    print(f"copper text to nearest pad/trace: {text_gap:.2f} mm")
    print(f"copper to board edge: {edge_gap:.2f} mm")
    ok = worst[0] >= MIN_CLEARANCE and text_gap >= 0.3 and edge_gap >= 1.0
    print("DRC", "OK" if ok else "FAILED")
    return ok


def svg_path(geom):
    polys = getattr(geom, "geoms", [geom])
    d = []
    for p in polys:
        for ring in [p.exterior, *p.interiors]:
            d.append("M" + " L".join(f"{x:.3f} {y:.3f}" for x, y in ring.coords) + "Z")
    return " ".join(d)


def write_laser_svg(burn):
    svg = f"""<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{W}mm" height="{H}mm" viewBox="0 0 {W} {H}">
  <title>ambient-control v{VERSION} - copper side (mirrored), black = burn</title>
  <path fill="#000" fill-rule="evenodd" d="{svg_path(burn)}"/>
</svg>
"""
    path = OUT / f"laser-copper-bottom-v{VERSION}.svg"
    path.write_text(svg)
    png = OUT / f"laser-copper-bottom-v{VERSION}-1200dpi.png"
    subprocess.run(["rsvg-convert", "--dpi-x", "1200", "--dpi-y", "1200", "-b", "white",
                    "-o", str(png), str(path)], check=True)
    subprocess.run(["magick", str(png), "-colorspace", "Gray", "-threshold", "50%",
                    "-units", "PixelsPerInch", "-density", "1200", str(png)], check=True)


def write_assembly_svg(all_copper):
    m = 8.0
    cw, ch = W + 2 * m, H + m + 66
    e = []

    def t(x, y, s, size=1.6, anchor="middle", extra=""):
        e.append(f'<text x="{x:.2f}" y="{y:.2f}" font-size="{size}" text-anchor="{anchor}" '
                 f'{extra}>{s}</text>')

    def outline(x0, y0, x1, y1, extra='stroke="#000"'):
        e.append(f'<rect x="{x0:.2f}" y="{y0:.2f}" width="{x1 - x0:.2f}" height="{y1 - y0:.2f}" '
                 f'fill="none" stroke-width="0.25" {extra}/>')

    e.append(f'<rect x="0" y="0" width="{W}" height="{H}" fill="#e9d6aa" stroke="#444" stroke-width="0.3"/>')
    e.append(f'<path d="{svg_path(all_copper)}" fill="#c87533" fill-opacity="0.28" fill-rule="evenodd"/>')

    # ESP32 module (approximate body; the header pins are what matter)
    x0, x1 = ESP_J2_X - 1.25, ESP_J3_X + 1.25
    y0, y1 = ESP_PIN1_Y - 5.5, esp_y(19) + 4.4
    e.append(f'<rect x="{x0}" y="{y0}" width="{x1 - x0}" height="{y1 - y0}" fill="none" '
             f'stroke="#1f4e9c" stroke-width="0.35" stroke-dasharray="1.2 0.8"/>')
    e.append(f'<rect x="{x0}" y="0" width="{x1 - x0}" height="{ESP_PIN1_Y + 1.3}" '
             f'fill="#1f4e9c" fill-opacity="0.12"/>')
    mx = (ESP_J2_X + ESP_J3_X) / 2
    t(mx, 9.5, "antenna ↑", 1.6, extra='fill="#1f4e9c"')
    t(mx, 38, "ESP32 DevKit", 2.0, extra='fill="#1f4e9c"')
    t(mx, 40.6, "38-pin", 1.6, extra='fill="#1f4e9c"')
    t(mx, y1 - 1.0, "USB-C ↓", 1.6, extra='fill="#1f4e9c"')
    for col_x, names, nets, anchor, dx in [(ESP_J2_X, J2, J2_NETS, "start", 1.8),
                                           (ESP_J3_X, J3, {}, "end", -1.8)]:
        outline(col_x - 1.27, esp_y(1) - 1.27, col_x + 1.27, esp_y(19) + 1.27)
        for i, nm in enumerate(names, start=1):
            used = i in nets
            t(col_x + dx, esp_y(i) + 0.4, nm, 1.05, anchor,
              f'fill="{"#b00" if used else "#555"}" font-weight="{"bold" if used else "normal"}"')

    for kind, *a in parts:
        if kind == "xh":
            ref, label, xs, y, supply = a
            outline(xs[0] - 2.45, y - 2.9, xs[-1] + 2.45, y + 2.85)
            e.append(f'<rect x="{xs[0] - 1.6:.2f}" y="{y + 2.85:.2f}" width="{xs[-1] - xs[0] + 3.2:.2f}" '
                     f'height="0.6" fill="#000"/>')  # latch/key side
            t(3.3, y + 0.1, label, 1.3, extra='font-weight="bold"')
            t(3.3, y + 1.7, supply, 1.0)
        elif kind == "axial":
            ref, value, pa, pb, (blen, bdia), band = a
            cx, cy = (pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2
            e.append(f'<rect x="{cx - blen / 2:.2f}" y="{cy - bdia / 2:.2f}" width="{blen}" height="{bdia}" '
                     f'rx="0.6" fill="#f5f0e0" stroke="#000" stroke-width="0.2"/>')
            if band:
                e.append(f'<rect x="{cx + blen / 2 - 1.2:.2f}" y="{cy - bdia / 2:.2f}" width="0.8" '
                         f'height="{bdia}" fill="#888"/>')
            t(cx, cy + 0.5, f"{ref} {value}", 1.15)
        elif kind == "ceramic":
            ref, value, pa, pb = a
            cx, cy = (pa[0] + pb[0]) / 2, (pa[1] + pb[1]) / 2
            e.append(f'<rect x="{cx - 1.2:.2f}" y="{cy - 2.4:.2f}" width="2.4" height="4.8" rx="1" '
                     f'fill="#f3c86b" stroke="#000" stroke-width="0.2"/>')
            t(cx + 1.6, cy + 0.4, f"{ref} {value}", 1.1, "start")
        elif kind == "radial":
            ref, value, pplus, pminus, dia, label_above = a
            cx, cy = (pplus[0] + pminus[0]) / 2, (pplus[1] + pminus[1]) / 2
            e.append(f'<circle cx="{cx}" cy="{cy}" r="{dia / 2}" fill="none" stroke="#000" stroke-width="0.25"/>')
            dx = pplus[0] - pminus[0]       # put the "+" on the outside of the + pad
            t(pplus[0] + (1.6 if dx >= 0 else -1.6), pplus[1] + 0.6, "+", 1.8, extra='font-weight="bold"')
            if label_above:
                t(cx, cy - dia / 2 - 0.6, f"{ref} {value}", 1.2)
            else:
                t(cx + dia / 2 + 0.6, cy + 0.4, f"{ref} {value}", 1.2, "start")
        elif kind == "terminal":
            ref, value, pg, pv = a
            outline(pg[0] - 2.6, pg[1] - 3.6, pv[0] + 2.6, pg[1] + 4.0)
            t(pg[0], pg[1] - 2.0, "GND", 1.1)
            t(pv[0], pv[1] - 2.0, "+5V", 1.1)
            t((pg[0] + pv[0]) / 2, pg[1] + 3.4, f"{ref} {value} (wires ↓)", 1.1)
        elif kind == "ptc":
            ref, value, pa, pb = a
            cx = (pa[0] + pb[0]) / 2
            outline(cx - 3.8, pa[1] - 1.2, cx + 3.8, pa[1] + 1.2)
            t(cx, pa[1] - 1.8, f"{ref} {value}", 1.1)

    for x, y, drill in pads:
        e.append(f'<circle cx="{x}" cy="{y}" r="{drill / 2}" fill="#fff" stroke="#000" stroke-width="0.15"/>')
    for x, y in MOUNT_HOLES:
        e.append(f'<circle cx="{x}" cy="{y}" r="{MOUNT_DRILL_R}" fill="#fff" stroke="#000" stroke-width="0.2"/>')
    for x, nm in [(X_5V, "5V"), (X_3V3, "3V3"), (X_GND, "GND"), (X_SIG, "SIG")]:
        t(x, FIRST_Y - 1.7, nm, 0.85)
    mic_y = next(y for label, *_, y in CONNECTORS if label == "MIC")
    for x, nm in zip(sig_xs(3), ["WS", "SCK", "SD"]):
        t(x, mic_y - 1.7, nm, 0.85)

    sy = H + 6
    e.append(f'<path d="M0 {sy} H50 M0 {sy - 1} V{sy + 1} M50 {sy - 1} V{sy + 1}" stroke="#000" stroke-width="0.3"/>')
    t(25, sy - 1.5, "50 mm - measure after printing (print at 100%, no scaling)", 1.8)
    notes = [
        f"ambient-control v{VERSION} - TOP (component) side. Copper is underneath, shown faintly.",
        "Sockets: JST-XH, pins left→right 5V · 3V3 · GND · SIG. 4-pin = 5V module, 3-pin = 3V3 module.",
        "  MQ7 / MQ2 (4-pin): VCC→5V, GND→GND, AO→SIG, 3V3 pin left empty, DO unused.",
        "  BUZ (4-pin): VCC/+→5V, GND/-→GND, I/O→SIG, 3V3 pin left empty.",
        "  MIC (5-pin, INMP441): VDD→3V3, GND→GND, WS→WS, SCK→SCK, SD→SD. Tie L/R to GND on the mic.",
        "  DHT (3-pin): VCC→3V3, DATA→SIG.   IO25 (3-pin): spare GPIO.",
        "R1,R3 10k · R2,R4 20k · R5 1k · R6 47Ω · C1,C2 1µF ceramic · C3 470µF/6.3V (6.3 mm) · C4 470µF/10V",
        "D1 1N5822 (band toward the right) · F1 PTC ~1.1A hold · J7 2-pin 5.08 mm screw terminal",
        "Drills: 1.0 headers/XH/PTC · 0.8 resistors/caps · 1.3 terminal · 1.4 diode · 3.2 mounting",
        "Red pin names = pins this board uses: check them against your DevKit's silkscreen.",
    ]
    for i, line in enumerate(notes):
        t(0, sy + 6 + i * 3.4, line, 2.0, "start")
    svg = f"""<?xml version="1.0" encoding="UTF-8"?>
<svg xmlns="http://www.w3.org/2000/svg" width="{cw}mm" height="{ch}mm" viewBox="{-m} {-m} {cw} {ch}"
     font-family="DejaVu Sans, Arial, sans-serif">
  <title>ambient-control v{VERSION} - assembly (top view, 1:1)</title>
  <rect x="{-m}" y="{-m}" width="{cw}" height="{ch}" fill="#fff"/>
  {chr(10).join("  " + x for x in e)}
</svg>
"""
    (OUT / f"assembly-top-v{VERSION}.svg").write_text(svg)


if __name__ == "__main__":
    all_copper, burn = build()
    ok = drc()
    write_laser_svg(burn)
    write_assembly_svg(all_copper)
    raise SystemExit(0 if ok else 1)
