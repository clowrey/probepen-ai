"""Small-signal model of one ProbePen front-end channel (numpy only): divider compensation, -3 dB and peaking
for all eight ranges, plus channel-to-channel crosstalk through the shared reference buffer.

    .venv/bin/python docs/afe_model.py            # the circuit as in hw/design.py
    .venv/bin/python docs/afe_model.py --old      # before 2026-12-18 (U3's switch grounding R29, 2 x 100 pF, no C40)

The RS8752 is a two-pole op-amp fitted to its datasheet (Runic RS875X, table 7.4: G = +1 / 2 / 5 / 10 give 250 / 130
/ 33 / 15 MHz): 160 MHz gain-bandwidth, second pole 320 MHz, 1.5 pF per input. 74LVC2G66: 8 R on, 3.5 pF off, 6 pF
on. Strays are estimates; `STRAYS` holds a low and a high set to show how much the result depends on them.
"""
import itertools
import sys

import numpy as np

GBW, P2, A0, RO = 160e6, 320e6, 1e5, 25.0


class Net:
    def __init__(self):
        self.el, self.nodes = [], {"0": 0}

    def n(self, a):
        return self.nodes.setdefault(a, len(self.nodes))

    def R(self, a, b, r):
        self.el.append(("Y", self.n(a), self.n(b), lambda w, r=r: 1 / r))

    def C(self, a, b, c):
        self.el.append(("Y", self.n(a), self.n(b), lambda w, c=c: 1j * w * c))

    def V(self, a, v=1.0):
        self.el.append(("V", self.n(a), 0, v))

    def opamp(self, p, m, o, cin):
        """Inputs p (+), m (-), output o; a two-pole open loop with RO in series."""
        self.C(p, "0", cin); self.C(m, "0", cin); self.C(p, m, cin / 2)
        i = f"{o}~int"
        w1, w2 = 2 * np.pi * GBW / A0, 2 * np.pi * P2
        self.el.append(("E", self.n(p), self.n(m), self.n(i), lambda w: A0 / ((1 + 1j * w / w1) * (1 + 1j * w / w2))))
        self.R(i, o, RO)

    def solve(self, freqs, out):
        n = len(self.nodes); nv = sum(e[0] in "VE" for e in self.el); res = []
        for f in np.atleast_1d(freqs):
            w = 2 * np.pi * f
            A = np.zeros((n + nv, n + nv), complex); b = np.zeros(n + nv, complex); k = n
            for e in self.el:
                if e[0] == "Y":
                    _, p, q, y = e; y = y(w)
                    A[p, p] += y; A[q, q] += y; A[p, q] -= y; A[q, p] -= y
                elif e[0] == "V":
                    A[e[1], k] = A[k, e[1]] = 1; b[k] = e[3]; k += 1
                else:
                    _, p, q, o, g = e; g = g(w)
                    A[o, k] = A[k, o] = 1; A[k, p] -= g; A[k, q] += g; k += 1
            A[0, :] = 0; A[:, 0] = 0; A[0, 0] = 1
            res.append(np.linalg.solve(A, b)[self.nodes[out]])
        return np.array(res)


NOMINAL = dict(cin=1.5e-12, c_node=3.4e-12, c_fb=0.3e-12, c_inv=0.4e-12, c_lega=0.5e-12, cs_off=3.5e-12, cs_on=6e-12,
               ron=8.0, c_sw_trace=0.8e-12)
STRAYS = {
    "nominal": {},
    "strays low": dict(cin=1e-12, c_node=2.0e-12, cs_off=2.5e-12, c_sw_trace=0.5e-12),
    "strays high": dict(cin=2e-12, c_node=4.4e-12, cs_off=5e-12, cs_on=9e-12, c_sw_trace=1.2e-12),
}


def channel(div, x3, lo, P, old=False):
    """div: /31.5 leg on; x3: U3 at x3.32 (x3.25 old); lo: U4 low gain. Output: the ADC input node."""
    n = Net()
    n.V("src"); n.R("src", "tip", 50)
    n.R("tip", "hv", 470e3); n.C("tip", "hv", 12.1e-12); n.C("hv", "0", 0.3e-12)
    n.R("hv", "vdiv", 470e3); n.C("hv", "vdiv", 12.1e-12)
    n.R("vdiv", "0", 470e3)                                    # leg C to REF_MID (AC ground)
    n.C("vdiv", "0", 2.2e-12 + P["c_node"])                    # C43 + BAV199, pads, track, trimmer footprint
    n.R("vdiv", "lega", 33e3); n.C("vdiv", "lega", (200e-12 if old else 168e-12) + 0.1e-12); n.C("lega", "0", P["c_lega"])
    if div:
        n.R("lega", "0", P["ron"]); n.C("lega", "0", P["cs_on"])
    else:
        n.C("lega", "0", P["cs_off"])
    n.opamp("vdiv", "fb", "vbuf", P["cin"])
    n.R("vbuf", "fb", 510); n.C("fb", "0", P["c_fb"])
    if old:                                                    # R29 220R to a switch that grounds it for x3.25
        n.R("fb", "gsw", 220)
        if x3:
            n.R("gsw", "0", P["ron"]); n.C("gsw", "0", P["cs_on"])
        else:
            n.C("gsw", "0", P["cs_off"])
    else:                                                      # R29 to its own return; the switch shorts R28 for x1
        n.R("fb", "0", 220); n.C("fb", "0", P["c_sw_trace"]); n.C("vbuf", "0", P["c_sw_trace"])
        if x3:
            n.C("vbuf", "0", P["cs_off"]); n.C("fb", "0", P["cs_off"])
        else:
            n.R("vbuf", "fb", P["ron"]); n.C("vbuf", "0", P["cs_on"] / 2); n.C("fb", "0", P["cs_on"] / 2)
    n.R("vbuf", "inv", 510)
    n.opamp("0", "inv", "out", P["cin"]); n.C("inv", "0", P["c_inv"])
    n.R("inv", "out", 1500)
    if not old:
        n.C("inv", "out", 1e-12)                               # C40
    n.R("inv", "swlo", 330); n.C("swlo", "0", 0.3e-12)
    if lo:
        n.R("swlo", "out", P["ron"]); n.C("swlo", "0", P["cs_on"])
    else:
        n.C("swlo", "0", P["cs_off"])
    n.C("out", "0", P["cs_off"] + 0.5e-12); n.R("out", "dcs", 10e3); n.C("dcs", "0", 10e-9)
    n.R("out", "adc", 49.9); n.C("adc", "0", 24e-12)           # R25 / C42 + AD9288 input
    return n


def table(P, old=False):
    f_lf = np.array([10.0, 1e6]); f = np.logspace(5, 9.2, 500)
    print("range                  tip FS     comp error  -3 dB      peak")
    for div, x3, lo in itertools.product((0, 1), (1, 0), (0, 1)):
        n = channel(div, x3, lo, P, old)
        lf = n.solve(f_lf, "adc"); h = np.abs(n.solve(f, "adc")) / abs(lf[1])
        below = np.where(h < 10 ** (-3 / 20))[0]
        name = f"{'/31.5' if div else '/3   '} {'x3.3' if x3 else 'x1  '} {'low gain ' if lo else 'high gain'}"
        print(f"{name}   ±{0.512 / abs(lf[0]):6.2f} V  {100 * (abs(lf[1]) / abs(lf[0]) - 1):+6.1f} %   "
              f"{f[below[0]] / 1e6 if len(below) else float('nan'):5.0f} MHz  {20 * np.log10(h.max()):+5.1f} dB at {f[h.argmax()] / 1e6:3.0f} MHz")


def crosstalk(shared):
    """CH1 at x1 with a full-scale signal on its least sensitive range drives current through its gain resistor into
    its return; CH2 sits on its most sensitive range (x3.32, high gain). LSB at CH2's ADC per frequency."""
    n = Net(); n.V("ref", 0.0); n.V("s1", 1.0)
    n.opamp("ref", "drv", "drv", 1.5e-12); n.R("drv", "rmid", 22.0); n.C("rmid", "0", 200e-9)
    n.opamp("s1", "fb1", "vb1", 1.5e-12); n.R("vb1", "fb1", 510); n.R("vb1", "fb1", 8.0); n.R("fb1", "drv", 220)
    n.R("vb1", "0", 510)
    n.opamp("rmid", "fb2", "vb2", 1.5e-12); n.R("vb2", "fb2", 510); n.R("fb2", "drv" if shared else "0", 220)
    n.R("vb2", "inv2", 510); n.opamp("0", "inv2", "o2", 1.5e-12); n.R("inv2", "o2", 1500); n.C("inv2", "o2", 1e-12)
    f = np.array([1e5, 1e6, 10e6, 30e6]); h = np.abs(n.solve(f, "o2")) * 0.95 / (1.024 / 256)
    return ", ".join(f"{x / 1e6:g} MHz {y:.2f}" for x, y in zip(f, h))


if __name__ == "__main__":
    old = "--old" in sys.argv
    for name, ch in STRAYS.items():
        P = dict(NOMINAL); P.update(ch)
        print(f"\n== {'before 2026-12-18' if old else 'as designed'}, {name}")
        table(P, old)
    print("\ncrosstalk, CH1 +-29 V full scale into CH2 on its 40 mV/div range (LSB):")
    print("  shared return:", crosstalk(True))
    print("  own return:   ", crosstalk(False))
