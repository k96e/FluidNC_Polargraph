#!/usr/bin/env python3
"""Reference implementation of the FluidNC Polargraph cord model and grid calibration.

Mirrors FluidNC/src/Kinematics/PolargraphModel.h and PolargraphCalib.cpp so the
firmware solver can be cross-checked offline, and is used by
tools/polargraph_sim_test.py to drive the Linux simulator.

Model (see PolargraphModel.h):
    anchor frame: left exit (0,0), right exit (D,0), Y up
    canvas -> anchor: P = (ox, oy) + R(theta) p
    cord length:  L_i = c_i + a_i*m_i + b_i*1e-6*m_i^2

Usage:
    python3 tools/polargraph_calib.py solve polargraph_cal.csv \\
        --grid 3x3 --pitch 300 250 --anchor-distance 1250 --origin 140 -1050 [--mode auto|8|10]

The CSV is what $Cal/Export writes: point,x_mm,y_mm,left_motor,right_motor.
Requires numpy.
"""
import argparse
import csv
import math
import sys
from dataclasses import dataclass, field, replace

import numpy as np

QUAD = 1e-6


@dataclass
class Params:
    D: float = 1000.0
    ox: float = 100.0
    oy: float = -1000.0
    theta: float = 0.0  # radians
    c: list = field(default_factory=lambda: [0.0, 0.0])
    a: list = field(default_factory=lambda: [1.0, 1.0])
    b: list = field(default_factory=lambda: [0.0, 0.0])

    def vec(self, n):
        v = [self.D, self.ox, self.oy, self.theta, self.c[0], self.a[0], self.c[1], self.a[1]]
        if n == 10:
            v += [self.b[0], self.b[1]]
        return np.array(v, dtype=float)

    def with_vec(self, v):
        p = replace(self, c=list(self.c), a=list(self.a), b=list(self.b))
        p.D, p.ox, p.oy, p.theta = v[0], v[1], v[2], v[3]
        p.c = [v[4], v[6]]
        p.a = [v[5], v[7]]
        if len(v) == 10:
            p.b = [v[8], v[9]]
        return p

    def config_lines(self):
        return [
            f"anchor_distance_mm: {self.D:.6f}",
            f"origin_x_mm: {self.ox:.6f}",
            f"origin_y_mm: {self.oy:.6f}",
            f"rotation_deg: {math.degrees(self.theta):.6f}",
            f"left_c_mm: {self.c[0]:.6f}",
            f"left_a: {self.a[0]:.6f}",
            f"left_b: {self.b[0]:.6f}",
            f"right_c_mm: {self.c[1]:.6f}",
            f"right_a: {self.a[1]:.6f}",
            f"right_b: {self.b[1]:.6f}",
        ]


def canvas_to_anchor(p, x, y):
    cs, sn = math.cos(p.theta), math.sin(p.theta)
    return p.ox + cs * x - sn * y, p.oy + sn * x + cs * y


def anchor_to_canvas(p, X, Y):
    cs, sn = math.cos(p.theta), math.sin(p.theta)
    dx, dy = X - p.ox, Y - p.oy
    return cs * dx + sn * dy, -sn * dx + cs * dy


def motor_to_length(p, i, m):
    return p.c[i] + p.a[i] * m + p.b[i] * QUAD * m * m


def length_to_motor(p, i, L):
    a = p.a[i]
    if a <= 0:
        return None
    d = L - p.c[i]
    disc = a * a + 4 * p.b[i] * QUAD * d
    if disc < 0:
        return None
    return 2 * d / (a + math.sqrt(disc))


def inverse(p, x, y):
    """Canvas point -> (left, right) motor positions, or None if unreachable."""
    X, Y = canvas_to_anchor(p, x, y)
    if not Y < 0:
        return None
    L0 = math.hypot(X, Y)
    L1 = math.hypot(X - p.D, Y)
    m0, m1 = length_to_motor(p, 0, L0), length_to_motor(p, 1, L1)
    if m0 is None or m1 is None:
        return None
    return m0, m1


def forward(p, m0, m1):
    """(left, right) motor positions -> canvas point."""
    L0, L1 = motor_to_length(p, 0, m0), motor_to_length(p, 1, m1)
    X = (L0 * L0 - L1 * L1 + p.D * p.D) / (2 * p.D)
    h2 = max(L0 * L0 - X * X, 0.0)
    return anchor_to_canvas(p, X, -math.sqrt(h2))


def grid_points(cols, rows, pitch_x, pitch_y):
    """Canvas points in serpentine order from the top-left (index 0 = point #1)."""
    pts = []
    for n in range(cols * rows):
        r, k = divmod(n, cols)
        col = k if r % 2 == 0 else cols - 1 - k
        pts.append((col * pitch_x, (rows - 1 - r) * pitch_y))
    return pts


def residuals(p, samples):
    r = np.empty(2 * len(samples))
    for k, (x, y, m0, m1) in enumerate(samples):
        fx, fy = forward(p, m0, m1)
        r[2 * k] = fx - x
        r[2 * k + 1] = fy - y
    return r


def lm_fit(samples, start, n, max_iterations=300):
    v = start.vec(n)
    r = residuals(start.with_vec(v), samples)
    cost = float(r @ r)
    lam = 1e-3
    for _ in range(max_iterations):
        J = np.empty((len(r), n))
        for j in range(n):
            h = 1e-6 * max(1.0, abs(v[j]))
            vp, vm = v.copy(), v.copy()
            vp[j] += h
            vm[j] -= h
            J[:, j] = (residuals(start.with_vec(vp), samples) - residuals(start.with_vec(vm), samples)) / (2 * h)
        JtJ, g = J.T @ J, J.T @ r
        improved = False
        while lam < 1e16:
            A = JtJ + lam * np.diag(np.maximum(np.diag(JtJ), 1e-12))
            try:
                delta = np.linalg.solve(A, -g)
            except np.linalg.LinAlgError:
                lam *= 10
                continue
            vt = v + delta
            rt = residuals(start.with_vec(vt), samples)
            ct = float(rt @ rt)
            if ct < cost:
                rel = (cost - ct) / max(cost, 1e-300)
                v, r, cost = vt, rt, ct
                lam = max(lam / 10, 1e-12)
                improved = True
                break
            lam *= 10
        if not improved or rel < 1e-15:
            break
    return start.with_vec(v)


def estimate_c(p, samples):
    p = replace(p, c=list(p.c), a=list(p.a), b=list(p.b))
    sums = [0.0, 0.0]
    for x, y, m0, m1 in samples:
        X, Y = canvas_to_anchor(p, x, y)
        L = (math.hypot(X, Y), math.hypot(X - p.D, Y))
        for i, m in enumerate((m0, m1)):
            sums[i] += L[i] - (p.a[i] * m + p.b[i] * QUAD * m * m)
    p.c = [s / len(samples) for s in sums]
    return p


def errors(p, samples):
    e = []
    for x, y, m0, m1 in samples:
        fx, fy = forward(p, m0, m1)
        e.append((fx - x, fy - y, math.hypot(fx - x, fy - y)))
    return e


def solve(samples, initial, mode="auto", rms_limit=1.0):
    """samples: list of (x, y, left_motor, right_motor).  Returns a dict."""
    start = replace(initial, b=[0.0, 0.0])
    start = estimate_c(start, samples)
    fit = lm_fit(samples, start, 8)
    rms8 = _rms(errors(fit, samples))
    out = {"params": fit, "n_params": 8, "rms_linear": None}
    if mode == "10" or (mode == "auto" and rms8 > rms_limit and len(samples) >= 6):
        fit = lm_fit(samples, fit, 10)
        out = {"params": fit, "n_params": 10, "rms_linear": rms8 if mode == "auto" else None}
    e = errors(out["params"], samples)
    out["errors"] = e
    out["rms"] = _rms(e)
    out["accepted"] = out["rms"] <= rms_limit
    return out


def _rms(e):
    return math.sqrt(sum(err * err for _, _, err in e) / len(e))


def read_csv(path):
    rows = []
    with open(path, newline="") as fh:
        for row in csv.reader(fh):
            if not row or not row[0].strip()[:1].isdigit():
                continue
            n, x, y, m0, m1 = row[:5]
            rows.append((int(n), float(x), float(y), float(m0), float(m1)))
    return rows


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("solve", help="fit the model to a $Cal/Export CSV")
    s.add_argument("csv")
    s.add_argument("--grid", default="3x3", help="COLSxROWS (default 3x3)")
    s.add_argument("--pitch", nargs=2, type=float, metavar=("X", "Y"), required=True)
    s.add_argument("--anchor-distance", type=float, required=True)
    s.add_argument("--origin", nargs=2, type=float, metavar=("X", "Y"), required=True,
                   help="canvas origin (bottom-left grid point) relative to the left exit point, Y up")
    s.add_argument("--rotation-deg", type=float, default=0.0)
    s.add_argument("--a", nargs=2, type=float, default=[1.0, 1.0], metavar=("LEFT", "RIGHT"))
    s.add_argument("--mode", choices=["auto", "8", "10"], default="auto")
    s.add_argument("--rms-limit", type=float, default=1.0)
    args = ap.parse_args(argv)

    cols, rows = (int(t) for t in args.grid.lower().split("x"))
    grid = grid_points(cols, rows, *args.pitch)
    samples = []
    for n, x, y, m0, m1 in read_csv(args.csv):
        gx, gy = grid[n - 1]
        if abs(gx - x) > 0.01 or abs(gy - y) > 0.01:
            sys.exit(f"point #{n} ({x},{y}) does not match the grid ({gx},{gy})")
        samples.append((x, y, m0, m1))
    init = Params(D=args.anchor_distance, ox=args.origin[0], oy=args.origin[1],
                  theta=math.radians(args.rotation_deg), a=list(args.a))
    r = solve(samples, init, args.mode, args.rms_limit)
    if r["rms_linear"] is not None:
        print(f"8-parameter RMS {r['rms_linear']:.3f} mm exceeded the limit; fitted 10 parameters")
    for (n, *_), (dx, dy, err) in zip(read_csv(args.csv), r["errors"]):
        print(f"#{n}  dx {dx:7.3f}  dy {dy:7.3f}  err {err:6.3f}")
    print(f"{r['n_params']}-parameter fit: RMS {r['rms']:.3f} mm -> {'ACCEPTED' if r['accepted'] else 'NOT ACCEPTED'}")
    for line in r["params"].config_lines():
        print("    " + line)


if __name__ == "__main__":
    main()
