"""Fixed pad escapes laid before any planned routing, for pads that the planned analog copper would otherwise box in.

The gain-switch control pins of U6 (74LVC2G66) sit between its analog pins, and the planned CH1/CH2 output and
switch tracks wrap the package; without a reserved escape, nothing can reach those two pins. Each gets a short
top-layer stub to a via under the package body; the router joins the via from the bottom layer.
Coordinates are board-datum mm (as PLACE in hw/gen_pcb.py). Drawn and locked by hw/route.py --tracks-only and
seen as fixed copper by hw/tools/plan_routes.py.
"""

_U6 = (59.8, 0.0)          # PLACE["U6"]; its pins 3 / 7 are at x = -0.33 / +0.32, y = -2.15 / +2.15

TRACKS = [   # (net, layer, width, x1, y1, x2, y2)
    ("CH2_GAIN_LO", "F", 0.15, _U6[0] - 0.33, -2.15, _U6[0] - 0.33, -1.05),
    ("CH1_GAIN_LO", "F", 0.15, _U6[0] + 0.32, 2.15, _U6[0] + 0.32, 1.05),
]
VIAS = [     # (net, x, y)
    ("CH2_GAIN_LO", _U6[0] - 0.33, -1.05),
    ("CH1_GAIN_LO", _U6[0] + 0.32, 1.05),
]

# RP2354B south pins 53..57 (0.4 mm pitch, pad ends at y = +5.35): two staggered via rows in the free patch
# between C28 and the ADC_AVDD track to C29 (x given for U1 at 94.5, shifted with it). Via centres keep 0.35 mm from other nets' copper
# (0.10 drill radius + 0.25 hole clearance); pins 54..56 pass between the two first-row vias to the second row.
from hardware.pcb_datum import PCB as _DATUM  # noqa: E402

_U1 = tuple(float(v) for v in _DATUM["rp2354b_xy"])
_DX = _U1[0] - 94.5        # the escapes below were drawn with U1 at x = 94.5
_SOUTH = [   # (net, pin x, waypoints..., via): the stub runs pin -> waypoints -> via on F.Cu
    ("CH1_DC_SENSE", 95.1, [(95.1, 5.45), (94.97, 5.58), (94.97, 6.925)], (95.32, 7.275)),  # down between C28 and the CH2 via
    ("CH2_DC_SENSE", 95.5, [], (95.44, 5.85)),
    ("VBUS_SENSE", 97.1, [], (97.35, 5.85)),
    ("BTN_DOWN_N", 95.9, [(95.9, 6.10)], (95.70, 6.65)),     # straight down past the first-row via, then over
    ("BTN_UP_N", 96.3, [], (96.30, 6.65)),
    ("BTN_MODE_N", 96.7, [], (96.90, 6.65)),
]
for _net, _px, _way, _via in _SOUTH:
    _px, _way, _via = _px + _DX, [(x + _DX, y) for x, y in _way], (_via[0] + _DX, _via[1])
    _pts = [(_px, 4.90), (_px, 5.35)] + _way + [_via]
    for (_x1, _y1), (_x2, _y2) in zip(_pts, _pts[1:]):
        TRACKS.append((_net, "F", 0.15, _x1, _y1, _x2, _y2))
    VIAS.append((_net, *_via))

# AD9288 (U2, LQFP-48, no exposed pad) mode pins S1 / S2 face the analog front end, whose planned tracks wrap that
# side of the package: each gets a stub inward past its pad to a via under the package body.
for _net, _py, _vy in (("ADC_S1", 0.75, 0.55), ("ADC_S2", 1.25, 1.45)):
    TRACKS.append((_net, "F", 0.15, 66.84, _py, 68.35, _vy))
    VIAS.append((_net, 68.35, _vy))

# CH2 DC-sense divider R24B / C41B sit in the front end, where the planned CH2_OUT track wraps them: a stub from
# R24B pad 2 to a via just north of it, clear of the CH2 test pad.
TRACKS.append(("CH2_DC_SENSE", "F", 0.15, 64.21, 7.50, 64.70, 6.60))
VIAS.append(("CH2_DC_SENSE", 64.70, 6.60))

# ADC analog ground returns. C46 / C47 (AVDD decoupling north and south of the ADC) have their AGND pad facing the
# ADC's west AGND pins 1 / 12; the AGND-GND tie R16 sits right at AGND pin 32 and GND pin 34, C49 (east AVDD
# decoupling) beside it.
TRACKS += [
    ("AGND", "F", 0.25, 66.42, -5.60, 66.42, -2.75),
    ("AGND", "F", 0.25, 66.42, 5.60, 66.42, 2.75),
    ("AGND", "F", 0.25, 75.16, -0.75, 76.65, -0.74),      # pin 32 -> R16 (AGND side)
    ("AGND", "F", 0.25, 76.65, -0.74, 77.65, -0.73),      #        -> C49 (AGND side)
    ("GND", "F", 0.25, 75.16, -1.75, 76.65, -1.76),       # pin 34 -> R16 (GND side): the star point
]

# ADC encode clocks: each is the outermost lane of its bus, drawn here along the board edge so the planned data
# lines stay inside it. From the MCU side of its 33R (R36A / R36B, beside the ADC) along y = -/+8.35 to a 45 deg
# short 45 deg corner just outside the pin, then straight into U1 pin 16 (GPIO16, north row) / pin 49 (GPIO40, south row), each just past its bus's D7.
_EDGE_Y = 8.35
_PIN_Y = 4.9035 + 0.39             # U1 pad outer end
for _net, _sgn, _pin_x in (("ADC_CLK_MCU", -1, _U1[0] - 3.8 + 4 * 0.4), ("ADC_CLKB_MCU", 1, _U1[0] - 3.8 + 8 * 0.4)):
    _r = (67.70 + 0.51, _sgn * 7.95)                           # R36A / R36B pad 1 (rotated 180: MCU side east)
    _pts = [_r, (_r[0] + 0.40, _sgn * _EDGE_Y), (_pin_x - 0.5, _sgn * _EDGE_Y), (_pin_x, _sgn * (_EDGE_Y - 0.5)),
            (_pin_x, _sgn * 4.9035)]
    for (_x1, _y1), (_x2, _y2) in zip(_pts, _pts[1:]):
        TRACKS.append((_net, "F", 0.13, round(_x1, 4), round(_y1, 4), round(_x2, 4), round(_y2, 4)))

# LCD lines, CellKeeper style: each pin's stub runs a short way inward from its pad to a via just inside the pin
# ring, near the edge of the +1V1 pour (staggered so no stub passes between two vias of other nets), then B.Cu
# west under the crystal to its pad on the LCD flex landing J4, which lies right below. The MCU pins are in the
# pads' top-to-bottom order (CS, RST, DC, SCK, MOSI), so the five B.Cu runs never cross.
_J4_X = 79.6                       # inside the J4 pads' east ends (pads x 76.7..79.7, 0.7 mm pitch)
_PIN_IN = _U1[0] - 4.9035 + 0.39   # inner end of the MCU's west pads
for _net, _pin_y, _via, _j4_y in (
        ("LCD_CS_N", -1.8, (-4.00, -1.80), 0.0),
        ("LCD_RST_N", -1.0, (-3.45, -1.25), 0.7),
        ("LCD_DC", 2.2, (-4.00, 2.20), 1.4),
        ("LCD_SCK", 3.0, (-4.00, 2.85), 2.1),
        ("LCD_MOSI", 3.4, (-3.35, 3.35), 2.8)):
    _vx, _vy = _U1[0] + _via[0], _via[1]
    TRACKS.append((_net, "F", 0.15, round(_PIN_IN, 4), _pin_y, round(_vx, 4), _vy))
    VIAS.append((_net, round(_vx, 4), _vy))
    _turn_x = _J4_X + abs(_vy - _j4_y)                        # 45 deg into the pad
    for (_x1, _y1), (_x2, _y2) in (((_vx, _vy), (_turn_x, _vy)), ((_turn_x, _vy), (_J4_X, _j4_y))):
        TRACKS.append((_net, "B", 0.15, round(_x1, 4), _y1, round(_x2, 4), _y2))

# Front-end range switches and offset PWMs (north pins 1 / 3 / 4 / 6 / 9 / 11): a short stub inward from each pad
# to a via just inside the pin ring, in two staggered rows (y -3.95 / -3.35) so neighbouring pins' vias keep
# 0.35 mm from each other's copper, and clear of pin 10's +1V1 stub; the router takes them from there to U8 / U11
# and the offset filters.
_N_PAD_IN = -4.8965 + 0.39        # inner end of the north pads
for _net, _dx, _via in (
        ("CH2_RNG_X3", 3.8, (3.80, -3.95)),        # pin 1, GPIO4
        ("CH1_OFS_PWM", 3.0, (3.05, -3.95)),       # pin 3, GPIO6
        ("CH2_OFS_PWM", 2.6, (2.60, -3.35)),       # pin 4, GPIO7
        ("CH1_RNG_DIV", 1.8, (1.80, -3.95)),       # pin 6, GPIO8
        ("CH1_RNG_X3", 0.6, (0.75, -3.95)),        # pin 9, GPIO11
        ("CH2_RNG_DIV", -0.2, (-0.35, -3.95))):    # pin 11, GPIO12
    _px = _U1[0] + _dx
    _vx, _vy = _U1[0] + _via[0], _via[1]
    TRACKS.append((_net, "F", 0.15, round(_px, 4), round(_N_PAD_IN, 4), round(_vx, 4), _vy))
    VIAS.append((_net, round(_vx, 4), _vy))
