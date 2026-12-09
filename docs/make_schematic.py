"""Generate the flight controller wiring diagram (docs/schematic.svg).

A builder's wiring diagram rather than a netlist sheet:

  * Every signal is a drawn, colour-coded wire from a Blue Pill pin to the
    module it drives. Nothing has to be matched up by label.
  * The Blue Pill headers are drawn in their physical order, as printed on the
    board's silkscreen, so the picture can be held next to the hardware.
  * Wires are routed so that no two signal wires cross. Only the I2C bus drops
    cross the bus lines, and a dot marks every real connection.
  * Power comes from three rails (VBAT, +5V, +3V3) explained in one block.

Every connection is taken from the firmware: the TIM4 compare registers give
the ESC pins, TIM2 input capture the receiver pin, Serial1 the GPS pins,
HWire(2, ...) the I2C pins, config.h the I2C addresses, and the ADC scaling
constant (112.81) the 10k/1k divider.

Run:  python3 docs/make_schematic.py
"""
import os

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "schematic.svg")
W, H = 1720, 1010

# ----------------------------------------------------------------- palette ---
INK = "#0f172a"
MUTED = "#64748b"
EDGE = "#334155"
PAPER = "#ffffff"
PCB = "#1e3a8a"
PCB_EDGE = "#172554"
PIN = "#e2e8f0"
C = {
    "VBAT": "#9f1239",
    "5V": "#dc2626",
    "3V3": "#ea580c",
    "GND": "#0f172a",
    "SDA": "#059669",
    "SCL": "#ca8a04",
    "UART": "#2563eb",
    "PWM": "#7c3aed",
    "PPM": "#0891b2",
    "TLM": "#db2777",
    "ADC": "#a16207",
    "LED": "#475569",
}
SANS = 'font-family="Inter, Segoe UI, Helvetica, Arial, sans-serif"'
MONO = 'font-family="JetBrains Mono, Consolas, DejaVu Sans Mono, monospace"'

s = []


def esc(t):
    return t.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;")


def txt(x, y, t, size=15, fill=INK, weight=400, anchor="start", mono=False, rot=None):
    tr = ' transform="rotate(%g %g %g)"' % (rot, x, y) if rot is not None else ""
    s.append('<text x="%g" y="%g" %s font-size="%g" font-weight="%d" fill="%s" '
             'text-anchor="%s"%s>%s</text>'
             % (x, y, MONO if mono else SANS, size, weight, fill, anchor, tr, esc(t)))


def rect(x, y, w, h, fill=PAPER, stroke=EDGE, sw=1.6, rx=8):
    s.append('<rect x="%g" y="%g" width="%g" height="%g" rx="%g" fill="%s" '
             'stroke="%s" stroke-width="%g"/>' % (x, y, w, h, rx, fill, stroke, sw))


def wire(pts, color, sw=3.2):
    d = " ".join("%g,%g" % p for p in pts)
    s.append('<polyline points="%s" fill="none" stroke="%s" stroke-width="%g" '
             'stroke-linejoin="round" stroke-linecap="round"/>' % (d, color, sw))


def dot(x, y, color):
    s.append('<circle cx="%g" cy="%g" r="5" fill="%s"/>' % (x, y, color))


def gnd(x, y, up=False):
    k = -1 if up else 1
    wire([(x, y), (x, y + 10 * k)], C["GND"], 2.4)
    for dx, dy in ((11, 10), (7, 15), (3, 20)):
        s.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" stroke-width="2.4"/>'
                 % (x - dx, y + dy * k, x + dx, y + dy * k, C["GND"]))


def rail(x, y, label, color, up=True, anchor="middle"):
    """Supply flag: a bar with the rail name, on the end of a stub."""
    k = -1 if up else 1
    wire([(x, y), (x, y + 12 * k)], color, 2.4)
    s.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" stroke-width="3"/>'
             % (x - 10, y + 12 * k, x + 10, y + 12 * k, color))
    txt(x, y + (12 * k) + (-7 if up else 19), label, 14, color, 700, anchor)


def resistor(x1, y1, x2, y2, color):
    """Zig-zag resistor between two points on a vertical or horizontal line."""
    n = 6
    pts = [(x1, y1)]
    vert = x1 == x2
    L = (y2 - y1) if vert else (x2 - x1)
    a, b = 0.2 * L, 0.8 * L
    for i in range(n + 1):
        t = a + (b - a) * i / n
        off = 0 if i in (0, n) else (8 if i % 2 else -8)
        pts.append((x1 + off, y1 + t) if vert else (x1 + t, y1 + off))
    pts.append((x2, y2))
    wire(pts, color, 2.4)


def led(x, y, color, up=True):
    """LED pointing along the current direction (up or down), centred at y."""
    k = -1 if up else 1
    tip = y + 10 * k
    base = y - 10 * k
    s.append('<polygon points="%g,%g %g,%g %g,%g" fill="%s" stroke="%s" stroke-width="1.6"/>'
             % (x - 11, base, x + 11, base, x, tip, color, INK))
    s.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" stroke-width="2.4"/>'
             % (x - 11, tip, x + 11, tip, INK))
    for dy in (-6, 2):
        s.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" stroke-width="1.6" '
                 'marker-end="url(#arr)"/>' % (x + 14, y + dy, x + 24, y + dy - 7, MUTED))


def module(x, y, w, h, title, sub=None, accent=EDGE, top=26):
    rect(x, y, w, h, PAPER, accent, 2)
    txt(x + 14, y + top, title, 17, INK, 700)
    if sub:
        txt(x + 14, y + top + 20, sub, 13.5, MUTED)


def pinlabel(x, y, t, anchor="middle"):
    txt(x, y, t, 12.5, MUTED, 600, anchor, mono=True)


# ------------------------------------------------------------------ canvas ---
s.append('<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 %d %d" width="%d" height="%d">'
         % (W, H, W, H))
s.append('<defs><marker id="arr" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" '
         'markerHeight="6" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="%s"/></marker>'
         '<marker id="flow" viewBox="0 0 10 10" refX="9" refY="5" markerWidth="7" '
         'markerHeight="7" orient="auto"><path d="M0,0 L10,5 L0,10 z" fill="%s"/></marker></defs>'
         % (MUTED, EDGE))
s.append('<rect width="%d" height="%d" fill="%s"/>' % (W, H, PAPER))

# ---------------------------------------------------------------- blue pill ---
# Physical header order, left to right, both rows read from the same end.
TOP = "B12 B13 B14 B15 A8 A9 A10 A11 A12 A15 B3 B4 B5 B6 B7 B8 B9 5V G 3.3".split()
BOT = "G G 3.3 R B11 B10 B1 B0 A7 A6 A5 A4 A3 A2 A1 A0 C15 C14 C13 VB".split()
X0, PITCH = 470, 40
BX, BY, BW, BH = 440, 430, 820, 160
TY, BOTY = BY + 18, BY + BH - 18
USED_T = {"A9", "A10", "B3", "B4", "B6", "B7", "B8", "B9", "5V", "G"}
USED_B = {0, 2, 4, 5, 7, 11, 15, 18}


def px(i):
    return X0 + PITCH * i


def tx(name):
    return px(TOP.index(name))


def bx(name, nth=0):
    return px([i for i, n in enumerate(BOT) if n == name][nth])


rect(BX, BY, BW, BH, PCB, PCB_EDGE, 2, 10)
for i, n in enumerate(TOP):
    used = n in USED_T and not (n == "G" and False)
    s.append('<rect x="%g" y="%g" width="14" height="14" rx="2" fill="%s" stroke="#0b1220"/>'
             % (px(i) - 7, TY - 7, "#facc15" if used else PIN))
    txt(px(i), TY + 30, n, 13, "#ffffff" if used else "#93a4c8", 700 if used else 400,
        "middle", mono=True)
for i, n in enumerate(BOT):
    used = i in USED_B
    s.append('<rect x="%g" y="%g" width="14" height="14" rx="2" fill="%s" stroke="#0b1220"/>'
             % (px(i) - 7, BOTY - 7, "#facc15" if used else PIN))
    txt(px(i), BOTY - 18, n, 13, "#ffffff" if used else "#93a4c8", 700 if used else 400,
        "middle", mono=True)
txt(BX + BW / 2, BY + BH / 2 + 2, "STM32F103C8T6  “Blue Pill”", 21, "#ffffff", 700, "middle")
txt(BX + BW / 2, BY + BH / 2 + 24, "pins drawn in silkscreen order · highlighted pins are used",
    13, "#bfdbfe", 400, "middle")

TOPEDGE, BOTEDGE = BY, BY + BH


def from_top(name, pts, color):
    x = tx(name)
    wire([(x, TY)] + [(x, TOPEDGE)] + pts, color)
    dot(x, TY, color)


def from_bot(x, pts, color):
    wire([(x, BOTY), (x, BOTEDGE)] + pts, color)
    dot(x, BOTY, color)


# ------------------------------------------------------------ power block ---
PX, PY = 30, 30
rect(PX, PY, 540, 300, "#f8fafc", "#cbd5e1", 1.4, 12)
txt(PX + 18, PY + 30, "POWER", 15, MUTED, 700)


def pbox(x, y, w, title, sub, color):
    rect(x, y, w, 56, PAPER, color, 2, 8)
    txt(x + 12, y + 23, title, 15, INK, 700)
    txt(x + 12, y + 43, sub, 12.5, MUTED)


def arrow(x1, y1, x2, y2, color):
    s.append('<line x1="%g" y1="%g" x2="%g" y2="%g" stroke="%s" stroke-width="3" '
             'marker-end="url(#flow)"/>' % (x1, y1, x2, y2, color))


pbox(PX + 18, PY + 48, 170, "3S LiPo", "11.1 V · VBAT rail", C["VBAT"])
pbox(PX + 250, PY + 48, 272, "ESC 1–4 power leads", "motors run straight off VBAT", C["VBAT"])
arrow(PX + 188, PY + 76, PX + 246, PY + 76, C["VBAT"])
pbox(PX + 250, PY + 130, 272, "ESC1 BEC  →  +5V rail", "ESC2–4 BEC: not connected", C["5V"])
s.append('<polyline points="%g,%g %g,%g %g,%g" fill="none" stroke="%s" stroke-width="3" '
         'marker-end="url(#flow)"/>' % (PX + 103, PY + 104, PX + 103, PY + 158, PX + 246, PY + 158, C["VBAT"]))
txt(PX + 112, PY + 135, "via ESC1", 12.5, MUTED)
pbox(PX + 250, PY + 212, 272, "Blue Pill 3.3 V regulator", "+5V in on the 5V pin → +3V3 out", C["3V3"])
arrow(PX + 386, PY + 186, PX + 386, PY + 208, C["5V"])
txt(PX + 18, PY + 232, "+5V feeds:", 13, C["5V"], 700)
txt(PX + 18, PY + 250, "Blue Pill, GPS, receiver, radio", 13, INK)
txt(PX + 18, PY + 272, "+3V3 feeds:", 13, C["3V3"], 700)
txt(PX + 18, PY + 290, "MPU-6050, HMC5883L, MS5611", 13, INK)

# ---------------------------------------------------------------- GPS (top) ---
GX, GYT, GW, GH = 600, 225, 200, 120
module(GX, GYT, GW, GH, "GPS", "u-blox · 57 600 baud")
gy = GYT + GH
from_top("A9", [(tx("A9"), gy)], C["UART"])
from_top("A10", [(tx("A10"), gy)], C["UART"])
pinlabel(tx("A9"), gy - 10, "RX")
pinlabel(tx("A10"), gy - 10, "TX")
rail(GX + 30, GYT, "+5V", C["5V"])
gnd(GX + 170, GYT, up=True)
pinlabel(GX + 30, GYT + 70, "VCC")
pinlabel(GX + 170, GYT + 70, "GND")

# --------------------------------------------------------------- LEDs (top) ---
for name, colr, ref, what in (("B3", "#16a34a", "green", "flight mode"),
                               ("B4", "#dc2626", "red", "error")):
    x = tx(name)
    wire([(x, TY), (x, TOPEDGE), (x, 400)], C["LED"])
    dot(x, TY, C["LED"])
    resistor(x, 400, x, 340, C["LED"])
    wire([(x, 340), (x, 322)], C["LED"])
    led(x, 310, colr, up=True)
    wire([(x, 300), (x, 282)], C["LED"])
    gnd(x, 282, up=True)
txt(tx("B3") - 16, 376, "100Ω", 12.5, MUTED, 600, "end")
txt(tx("B3") - 16, 316, "green", 12.5, "#16a34a", 700, "end")
txt(tx("B4") + 18, 376, "100Ω", 12.5, MUTED, 600, "start")
txt(tx("B4") + 28, 300, "red", 12.5, "#dc2626", 700, "start")
txt((tx("B3") + tx("B4")) / 2, 206, "LEDs", 14, INK, 700, "middle")
txt((tx("B3") + tx("B4")) / 2, 224, "green = flight mode", 12, MUTED, 400, "middle")
txt((tx("B3") + tx("B4")) / 2, 240, "red = error", 12, MUTED, 400, "middle")

# ---------------------------------------------------------- ESCs and motors ---
EX, EW, EH = 1290, 196, 60
ESC = (("B6", "ESC1", "M1", "front-right", "CCW", True),
       ("B7", "ESC2", "M2", "rear-right", "CW", False),
       ("B8", "ESC3", "M3", "rear-left", "CCW", False),
       ("B9", "ESC4", "M4", "front-left", "CW", False))
for k, (pin, ref, mot, pos, rot, bec) in enumerate(ESC):
    yc = 70 + 78 * k
    from_top(pin, [(tx(pin), yc), (EX, yc)], C["PWM"])
    rect(EX, yc - EH / 2, EW, EH, PAPER, C["PWM"], 2, 8)
    txt(EX + 12, yc - 8, ref + "  ·  " + pin, 15, INK, 700)
    txt(EX + 12, yc + 12, "BEC +5V → 5V rail" if bec else "BEC +5V: not connected",
        12, C["5V"] if bec else MUTED, 600 if bec else 400)
    txt(EX + 12, yc + 26, "GND → common ground", 11, MUTED)
    mx = EX + EW + 70
    wire([(EX + EW, yc), (mx - 24, yc)], C["VBAT"], 2.4)
    s.append('<circle cx="%g" cy="%g" r="24" fill="#f1f5f9" stroke="%s" stroke-width="2"/>'
             % (mx, yc, EDGE))
    txt(mx, yc + 6, mot, 15, INK, 700, "middle")
    txt(mx + 34, yc - 4, pos, 13, INK, 600)
    txt(mx + 34, yc + 14, rot, 13, MUTED)
    txt(EX - 10, yc - 8, "PWM", 11.5, C["PWM"], 700, "end") if k == 0 else None
txt(EX, 18, "1000–2000 µs @ 250 Hz", 12.5, MUTED)

# power pins on the top header
rail(tx("5V"), TOPEDGE, "+5V", C["5V"])
wire([(tx("5V"), TY), (tx("5V"), TOPEDGE)], C["5V"])
dot(tx("5V"), TY, C["5V"])
wire([(tx("G"), TY), (tx("G"), TOPEDGE - 14)], C["GND"])
dot(tx("G"), TY, C["GND"])
gnd(tx("G"), TOPEDGE - 14, up=True)

# ------------------------------------------------------- I2C bus (bottom) ---
BUS = (("GND", bx("G"), 640), ("3V3", bx("3.3"), 662),
       ("SDA", bx("B11"), 684), ("SCL", bx("B10"), 706))
BUS_L = 40
for net, x, y in BUS:
    from_bot(x, [(x, y), (BUS_L, y)], C[net])
txt(BUS_L, 626, "I²C2 bus  ·  400 kHz", 13.5, INK, 700)
for net, x, y in BUS:
    lbl = {"3V3": "+3V3"}.get(net, net)
    txt(x + 8, y - 5, lbl, 12, C[net], 700)

SENS = (("MPU-6050", "gyro + accel · 0x68"),
        ("HMC5883L", "compass · 0x1E"),
        ("MS5611", "barometer · 0x77"))
SX0, SW_, SGAP, SYT = 40, 150, 12, 772
for k, (name, sub) in enumerate(SENS):
    x = SX0 + k * (SW_ + SGAP)
    pins = [("VCC", "3V3", 21), ("GND", "GND", 57), ("SCL", "SCL", 93), ("SDA", "SDA", 129)]
    for lab, net, off in pins:
        px_ = x + off
        y = dict((n, yy) for n, _, yy in BUS)[net]
        wire([(px_, y), (px_, SYT)], C[net], 2.6)
        dot(px_, y, C[net])
    rect(x, SYT, SW_, 96, PAPER, EDGE, 2, 8)
    for lab, net, off in pins:
        pinlabel(x + off, SYT + 18, lab)
    txt(x + 12, SYT + 52, name, 16, INK, 700)
    txt(x + 12, SYT + 72, sub, 12.5, MUTED)
txt(SX0, SYT + 124, "MS5611: CSB to GND for address 0x77, PS high for I²C.", 12.5, MUTED)
txt(SX0, SYT + 142, "Use 3.3 V modules or modules with their own regulator.", 12.5, MUTED)

# ------------------------------------------------------ telemetry (bottom) ---
TXX = bx("B0")
TBX, TBY = TXX - 46, 772
from_bot(TXX, [(TXX, TBY)], C["TLM"])
module(TBX, TBY, 176, 96, "433 MHz radio", None, C["TLM"], top=50)
pinlabel(TXX, TBY + 18, "DATA")
txt(TBX + 14, TBY + 70, "telemetry TX", 12.5, MUTED)
rail(TBX + 150, TBY + 96, "+5V", C["5V"], up=False)
gnd(TBX + 112, TBY + 96)
txt(TXX + 8, 740, "B0", 12, C["TLM"], 700)

# ------------------------------------------------------ battery sense (A4) ---
AX = bx("A4")
JX, JY = AX + 60, 720
from_bot(AX, [(AX, JY), (JX, JY)], C["ADC"])
dot(JX, JY, C["ADC"])
resistor(JX, 640, JX, JY, C["ADC"])
rail(JX, 640, "VBAT", C["VBAT"])
resistor(JX, JY, JX, 800, C["ADC"])
gnd(JX, 800)
txt(JX + 16, 676, "R3 10 kΩ", 13, INK, 600)
txt(JX + 16, 766, "R4 1 kΩ", 13, INK, 600)
txt(AX - 8, 700, "A4", 12, C["ADC"], 700, "end")
txt(JX - 60, 870, "battery sense", 13.5, INK, 700)
txt(JX - 60, 888, "1:11 divider", 12.5, MUTED)

# ---------------------------------------------------------- receiver (A0) ---
RX_ = bx("A0")
RBX, RBY = RX_ - 40, 812
from_bot(RX_, [(RX_, RBY)], C["PPM"])
module(RBX, RBY, 196, 96, "RC receiver", None, C["PPM"], top=50)
pinlabel(RX_, RBY + 18, "PPM")
txt(RBX + 14, RBY + 70, "6 ch, PPM / CPPM sum", 12.5, MUTED)
rail(RBX + 168, RBY + 96, "+5V", C["5V"], up=False)
gnd(RBX + 128, RBY + 96)

# ----------------------------------------------------------- C13 on board ---
CX = bx("C13")
wire([(CX, BOTY), (CX, BOTEDGE + 26)], C["LED"], 2)
dot(CX, BOTY, C["LED"])
txt(CX, BOTEDGE + 44, "on-board LED", 12.5, INK, 600, "middle")
txt(CX, BOTEDGE + 60, "GPS fix", 12, MUTED, 400, "middle")

# ------------------------------------------------------- legend and title ---
LX, LY = 1330, 640
rect(LX, LY, 360, 240, "#f8fafc", "#cbd5e1", 1.4, 12)
txt(LX + 18, LY + 28, "WIRE COLOURS", 13.5, MUTED, 700)
items = (("5V", "+5V"), ("3V3", "+3V3"), ("VBAT", "battery"), ("GND", "ground"),
         ("SDA", "I²C SDA"), ("SCL", "I²C SCL"), ("UART", "GPS serial"),
         ("PWM", "ESC signal"), ("PPM", "receiver PPM"), ("TLM", "telemetry"),
         ("ADC", "battery sense"), ("LED", "LEDs"))
for i, (k, lab) in enumerate(items):
    cx = LX + 20 + (i % 2) * 172
    cy = LY + 54 + (i // 2) * 30
    wire([(cx, cy - 5), (cx + 30, cy - 5)], C[k], 4)
    txt(cx + 40, cy, lab, 13.5, INK)

txt(LX, LY + 276, "STM32 Quadcopter Flight Controller", 16, INK, 700)
txt(LX, LY + 296, "Wiring diagram · nets taken from the firmware", 12.5, MUTED)
txt(LX, LY + 314, "Pins are silkscreen labels: B6 = PB6, A0 = PA0.", 12.5, MUTED)
txt(LX, LY + 332, "Props off for every bench test.", 12.5, C["5V"], 700)

s.append("</svg>")
with open(OUT, "w") as f:
    f.write("\n".join(s))
print("wrote", OUT)
