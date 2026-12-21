"""Small-signal model of both ProbePen front-end channels (numpy only, about a second to run): divider compensation,
bandwidth and peaking of the eight ranges, channel-to-channel crosstalk, and the x1 switch's DC non-linearity.

    .venv/bin/python docs/afe_model.py          # the circuit in hw/design.py
    .venv/bin/python docs/afe_model.py --old    # the circuit before 2026-12-18

Where the numbers come from (typical values; nothing here is measured on a board):
- RS8752: two poles, a delay and an output resistance fitted to the Runic datasheet's G = 1/2/5/10 bandwidths and its
  capacitive-load curves (fig. 2 and 4). The fit is within about 25 % in frequency and 1.5 dB in peaking.
- 74LVC2G66: Nexperia, VCC 3.3 V: 5 pF off, 9.5 pF on. On-resistance against voltage: TI SN74LVC2G66 fig. 1 (VCC 3 V).
- BAV199: 2 pF per diode at 0 V, less in reverse. AD9288: 2 pF, +-512 mV about 0.3 VD.
- Copper: track lengths and pad areas of the routed board over a plane 0.21 mm away (0.095 pF/mm, 0.37 nH/mm).
"""
import itertools
import sys

import numpy as np

OPAMP = dict(ft=140e6, p2=986e6, ro=51.0, td=396e-12, a0=10 ** 5.5, cc=0.5e-12, cd=0.5e-12)
OPAMP_HI = dict(ft=139e6, p2=1730e6, ro=33.0, td=302e-12, a0=10 ** 5.5, cc=1e-12, cd=1e-12)   # 2 pF input fit
CURRENT = dict(old=False, c43=0.0, leg_a=168e-12, c40=1e-12, c42=22e-12, c55=100e-9,
               ron=8.0, c_on=9.5e-12, c_off=5e-12, diode=2.8e-12, copper=1.0, m=OPAMP)
OLD = dict(CURRENT, old=True, c43=2.2e-12, leg_a=200e-12, c40=0.0, c55=0.0)
STRAYS = {"low strays": dict(copper=0.7, diode=2.2e-12, ron=6.0), "nominal": {},
          "high strays": dict(copper=1.3, diode=3.6e-12, ron=11.0, c_on=14e-12, c_off=6e-12, m=OPAMP_HI)}
LSB = 1.024 / 256


class Net:
    """Nodal analysis, solved for all frequencies at once. Node "0" is AGND."""

    def __init__(self):
        self.nodes, self.g, self.c, self.l, self.o, self.v = {}, [], [], [], [], []

    def i(self, a):
        return -1 if a == "0" else self.nodes.setdefault(a, len(self.nodes))

    def R(self, a, b, r): self.g.append((self.i(a), self.i(b), 1 / r))
    def C(self, a, b, c): self.c.append((self.i(a), self.i(b), c))
    def L(self, a, b, l, r): self.l.append((self.i(a), self.i(b), l, r))
    def V(self, a, v): self.v.append((self.i(a), v))

    def opamp(self, p, m, o, k):
        self.C(p, "0", k["cc"]); self.C(m, "0", k["cc"]); self.C(p, m, k["cd"])
        self.o.append((self.i(p), self.i(m), self.i(o), k))

    def solve(self, f):
        w = 2j * np.pi * np.atleast_1d(f).astype(float); n = len(self.nodes); t = n + len(self.v)
        y = np.zeros((len(w), t, t), complex); b = np.zeros((len(w), t, 1), complex)

        def stamp(p, q, adm):
            for a, c, s in ((p, p, 1), (q, q, 1), (p, q, -1), (q, p, -1)):
                if a >= 0 and c >= 0:
                    y[:, a, c] += s * adm
        for p, q, g in self.g: stamp(p, q, g)
        for p, q, c in self.c: stamp(p, q, w * c)
        for p, q, l, r in self.l: stamp(p, q, 1 / (w * l + r))
        for p, m, o, k in self.o:
            a = k["a0"] / (1 + w * k["a0"] / (2 * np.pi * k["ft"])) / (1 + w / (2 * np.pi * k["p2"])) * np.exp(-w * k["td"])
            y[:, o, o] += 1 / k["ro"]
            if p >= 0: y[:, o, p] -= a / k["ro"]
            if m >= 0: y[:, o, m] += a / k["ro"]
        for j, (a, v) in enumerate(self.v):
            y[:, a, n + j] = y[:, n + j, a] = 1; b[:, n + j, 0] = v
        x = np.linalg.solve(y, b)
        return lambda name: x[:, self.nodes[name], 0]


def board(p, ch1, ch2, src):
    """Both channels; chN = (divider /31.5 on, U3 at x3.3, U4 low gain); src = tip volts (CH1, CH2)."""
    s, m, k = Net(), p["m"], p["copper"]
    s.V("ref_set", 0.0)
    s.opamp("ref_set", "drv", "drv", m); s.C("drv", "0", 2.3e-12)          # U7A
    s.R("drv", "r33", 22.0)
    for a, b, mm in (("u8", "a", 7.2), ("a", "b", 2.5), ("b", "c", 2.7), ("c", "r33", 3.2), ("u11", "c", 3.2),
                     ("r33", "u7b", 10.0), ("u7b", "d", 10.8), ("d", "n2", 4.1), ("d", "n1", 2.5)):
        s.L(a, b, mm * 0.37e-9, mm * 0.0033)                                 # REF_MID track
    for a, c in (("n1", 100e-9), ("n2", 100e-9), ("u8", p["c55"]), ("b", p["c55"])):   # C37B, C37A, C55, C55B
        if c: s.L(a, a + "c", 1e-9, 0.02); s.C(a + "c", "0", c)
    for a in ("a", "c", "u7b"): s.C(a, "0", 2e-12)
    s.opamp("u7b", "bufb", "bufb", m); s.C("bufb", "0", 2.5e-12)            # U7B
    for ch, (div, x3, lo), foot, ret in ((1, ch1, "u8", "bufb"), (2, ch2, "u11", "drv")):
        q = lambda name: f"{name}{ch}"
        s.V(q("src"), src[ch - 1]); s.R(q("src"), q("tip"), 25)
        s.R(q("tip"), q("hv"), 470e3); s.C(q("tip"), q("hv"), 12.1e-12); s.C(q("hv"), "0", 0.3e-12)
        s.R(q("hv"), q("vdiv"), 470e3); s.C(q("hv"), q("vdiv"), 12.1e-12)
        s.R(q("vdiv"), foot, 470e3); s.C(q("vdiv"), "0", p["c43"] + p["diode"] + k * 2.7e-12)
        s.R(q("vdiv"), q("leg"), 33e3); s.C(q("vdiv"), q("leg"), p["leg_a"]); s.C(q("leg"), "0", k * 1.05e-12)
        if div: s.R(q("leg"), foot, p["ron"]); s.C(q("leg"), "0", p["c_on"] / 2); s.C(foot, "0", p["c_on"] / 2)
        else: s.C(q("leg"), "0", p["c_off"])
        s.opamp(q("vdiv"), q("fb"), q("vbuf"), m); s.R(q("vbuf"), q("fb"), 510)                  # U3
        s.C(q("vbuf"), "0", k * 3.5e-12); s.C(q("fb"), "0", k * (0.8e-12 if p["old"] else 2.2e-12))
        if p["old"]:                                                        # R29 to a switch that grounds it for x3.25
            s.R(q("fb"), q("gsw"), 220); s.C(q("gsw"), "0", k * 0.8e-12 + (p["c_on"] if x3 else p["c_off"]))
            if x3: s.R(q("gsw"), "drv", p["ron"])
        else:                                                               # the switch shorts R28 for x1
            s.R(q("fb"), ret, 220)
            c = p["c_off"] if x3 else p["c_on"] / 2
            s.C(q("vbuf"), "0", c); s.C(q("fb"), "0", c)
            if not x3: s.R(q("vbuf"), q("fb"), p["ron"])
        s.R(q("vbuf"), q("inv"), 510); s.opamp("0", q("inv"), q("out"), m); s.C(q("inv"), "0", k * 1.5e-12)     # U4
        s.R(q("inv"), q("out"), 1500); s.C(q("inv"), q("out"), p["c40"])
        s.R(q("inv"), q("sw"), 330); c = p["c_on"] / 2 if lo else p["c_off"]
        s.C(q("sw"), "0", c + k * 0.5e-12); s.C(q("out"), "0", c + k * 2.8e-12)
        if lo: s.R(q("sw"), q("out"), p["ron"])
        s.R(q("out"), q("adc"), 49.9); s.C(q("adc"), "0", p["c42"] + 2.6e-12)
    return s


def codes(p, ch1, ch2, src, f, ch):
    v = board(p, ch1, ch2, src).solve(f)
    return np.abs(v(f"adc{ch}") - v(f"n{ch}")) / LSB


def table(p):
    f = np.logspace(6, 9, 260)
    print("range                  full scale   HF/DC error   -3 dB     peak")
    for r in itertools.product((0, 1), (1, 0), (0, 1)):
        dc, hf = codes(p, r, r, (1, 0), [10, 1e6], 1); h = codes(p, r, r, (1, 0), f, 1) / hf
        print(f"{'/31.5' if r[0] else '/3   '} {'x3.3' if r[1] else 'x1  '} {'low gain ' if r[2] else 'high gain'}   +-{128 / dc:5.2f} V"
              f"   {100 * (hf / dc - 1):+6.1f} %   {f[np.argmax(h < 0.7079)] / 1e6:5.0f} MHz   {20 * np.log10(h.max()):+5.1f} dB at {f[h.argmax()] / 1e6:3.0f} MHz")


def crosstalk(p):
    f = np.array([1e6, 5e6, 10e6, 30e6]); hi, lo, small = (1, 0, 0), (1, 0, 1), (0, 1, 0)
    print("crosstalk in LSB at 1 / 5 / 10 / 30 MHz")
    for name, c1, c2, src, ch in (("CH1 28 V on +-29 V -> CH2 on +-5.3 V ", lo, hi, (28, 0), 2), ("CH2 28 V on +-29 V -> CH1 on +-5.3 V ", hi, lo, (0, 28), 1),
                                  ("CH1 5 V on +-5.3 V -> CH2 on +-5.3 V ", hi, hi, (5, 0), 2), ("CH1 28 V on +-29 V -> CH2 on +-0.16 V", lo, small, (28, 0), 2)):
        print("  " + name, " ".join(f"{x:5.1f}" for x in codes(p, c1, c2, src, f, ch)))


def linearity(p):
    """Largest deviation from a straight line over the screen: the switches' on-resistance moves with the signal."""
    ron = lambda v: np.interp(v, [0, .5, 1, 1.25, 1.5, 2, 2.2, 2.5, 3], [5, 5.8, 7.3, 8.2, 8.5, 10.8, 11.5, 9.5, 7.4])
    x = np.linspace(-.98, .98, 401); vb = x * (1 if p["old"] else 1 + 1 / (1 / 510 + 1 / ron(.9785 + x)) / 220)
    for name, lo in (("+-5.3 V", 0), ("+-29 V", 1)):
        out = 0 * x
        for _ in range(40): out = vb * (1 / (1 / 1500 + 1 / (330 + ron(.9785 - out))) if lo else 1500) / 510
        ok = np.abs(out) < 0.512; e = out[ok] - np.polyval(np.polyfit(x[ok], out[ok], 1), x[ok])
        print(f"  non-linearity on {name}: {np.abs(e).max() / LSB:.1f} LSB")


if __name__ == "__main__":
    base = OLD if "--old" in sys.argv else CURRENT
    for label, change in STRAYS.items():
        print(f"\n== {label}"); table(dict(base, **change))
    print(); crosstalk(base); linearity(base)
