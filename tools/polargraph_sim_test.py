#!/usr/bin/env python3
"""End-to-end test of the Polargraph calibration flow on the Linux simulator.

Build the simulator first:   pio run -e linux_x86_64
Then run:                    python3 tools/polargraph_sim_test.py [--quadratic]

The simulator moves its motors exactly as commanded but knows nothing about
the physical machine, so this script plays both the machine and the operator:

  * A "true" machine (geometry, per-cord scale, optional quadratic winding
    term) that differs from the rough values in config.yaml decides where the
    pen really is for any motor positions.
  * The "operator" jogs until the true pen sits on each grid point (with a
    little alignment noise) and records it, exactly as on real hardware.

It then checks: drawing is refused before referencing; the fit is accepted;
the firmware fit matches tools/polargraph_calib.py; pen accuracy over the work
area after $Cal/Apply; $Cal/Save round-trips; and after a "power cycle" with
the pen left off the reference point, jog + $Cal/Ref restores accuracy.
"""
import argparse
import json
import math
import os
import queue
import random
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import replace

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import polargraph_calib as pc  # noqa: E402

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

CONFIG = """name: Polargraph simulator
board: none
kinematics:
  Polargraph:
    anchor_distance_mm: {D}
    origin_x_mm: {ox}
    origin_y_mm: {oy}
    grid_cols: {cols}
    grid_rows: {rows}
    grid_pitch_x_mm: {px}
    grid_pitch_y_mm: {py}
    cal_feed_mm_per_min: 6000
axes:
  x:
    steps_per_mm: 80
    max_rate_mm_per_min: 12000
    acceleration_mm_per_sec2: 2000
    max_travel_mm: 2000
    motor0:
      standard_stepper:
        step_pin: gpio.2
        direction_pin: gpio.4
  y:
    steps_per_mm: 80
    max_rate_mm_per_min: 12000
    acceleration_mm_per_sec2: 2000
    max_travel_mm: 2000
    motor0:
      standard_stepper:
        step_pin: gpio.12
        direction_pin: gpio.13
  z:
    steps_per_mm: 100
    max_rate_mm_per_min: 3000
    acceleration_mm_per_sec2: 500
    max_travel_mm: 10
    motor0:
      standard_stepper:
        step_pin: gpio.14
        direction_pin: gpio.15
"""


class Sim:
    def __init__(self, program, workdir, log):
        self.log = log
        self.p = subprocess.Popen([program], cwd=workdir, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, bufsize=0)
        self.lines = queue.Queue()
        self.status = None
        self.all = []
        threading.Thread(target=self._reader, daemon=True).start()
        self.expect(lambda l: l.startswith("Grbl "), 20)

    def _reader(self):
        for raw in iter(self.p.stdout.readline, b""):
            line = raw.decode(errors="replace").rstrip()
            self.all.append(line)
            self.log.write(line + "\n")
            if line.startswith("<"):
                self.status = line
            else:
                self.lines.put(line)

    def expect(self, pred, timeout=30):
        end = time.time() + timeout
        got = []
        while time.time() < end:
            try:
                line = self.lines.get(timeout=0.1)
            except queue.Empty:
                continue
            got.append(line)
            if pred(line):
                return got
        raise TimeoutError("timed out; got:\n" + "\n".join(got[-20:]))

    def send(self, line):
        self.log.write(">> " + line + "\n")
        self.p.stdin.write((line + "\n").encode())

    def cmd(self, line, timeout=60):
        """Sends a line, returns (ok, output lines)."""
        self.send(line)
        got = self.expect(lambda l: l == "ok" or l.startswith("error"), timeout)
        return got[-1] == "ok", got[:-1]

    def must(self, line, timeout=60):
        ok, out = self.cmd(line, timeout)
        if not ok:
            raise AssertionError(f"{line} failed:\n" + "\n".join(out))
        return out

    def realtime(self, ch):
        self.p.stdin.write(ch)

    def state(self):
        self.status = None
        self.realtime(b"?")
        end = time.time() + 5
        while self.status is None and time.time() < end:
            time.sleep(0.01)
        m = re.match(r"<(\w+)[|:].*MPos:([-\d.]+),([-\d.]+)", self.status or "")
        if not m:
            raise AssertionError(f"bad status {self.status!r}")
        return m.group(1), float(m.group(2)), float(m.group(3))

    def wait_idle(self, timeout=60):
        end = time.time() + timeout
        idle_count = 0
        while time.time() < end:
            st, _, _ = self.state()
            idle_count = idle_count + 1 if st == "Idle" else 0
            if idle_count >= 3:
                return
            time.sleep(0.02)
        raise TimeoutError("machine did not become idle")

    def motors(self):
        out = self.must("$Cal/Show")
        for line in out:
            m = re.search(r"motors: left ([-\d.]+) right ([-\d.]+)", line)
            if m:
                return float(m.group(1)), float(m.group(2))
        raise AssertionError("no motor positions in $Cal/Show")

    def reset(self):
        self.realtime(b"\x18")
        time.sleep(0.5)
        self.expect(lambda l: l.startswith("Grbl "), 10)

    def close(self):
        self.p.kill()
        self.p.wait()


def check(cond, msg):
    print(("  PASS  " if cond else "  FAIL  ") + msg)
    if not cond:
        raise SystemExit(1)


def jog_motors_to(sim, model, m, feed=3000):
    """Jog so the firmware motor positions end at m, given its current model."""
    x, y = pc.forward(model, *m)
    sim.must(f"$J=G53G90G21X{x:.4f}Y{y:.4f}F{feed}")
    sim.wait_idle()


def accuracy(sim, truth, points, label, offset=(0.0, 0.0)):
    """offset: firmware motor position minus the true machine's motor position
    (non-zero once $Cal/Ref has re-numbered the motors)."""
    worst = 0.0
    for x, y in points:
        sim.must(f"G90G1X{x:.3f}Y{y:.3f}F6000")
        sim.must("G4P0.01")
        sim.wait_idle()
        m = sim.motors()
        tx, ty = pc.forward(truth, m[0] - offset[0], m[1] - offset[1])
        worst = max(worst, math.hypot(tx - x, ty - y))
    print(f"  {label}: worst pen error {worst:.3f} mm over {len(points)} points")
    return worst


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--program", default=os.path.join(REPO, ".pio/build/linux_x86_64/program"))
    ap.add_argument("--quadratic", action="store_true", help="true machine has multi-layer winding (b != 0)")
    ap.add_argument("--noise", type=float, default=0.2, help="operator alignment error, mm (1 sigma)")
    ap.add_argument("--grid", default="3x3")
    ap.add_argument("--keep", action="store_true", help="keep the work directory")
    args = ap.parse_args()

    cols, rows = (int(t) for t in args.grid.split("x"))
    # Keep the work area between the exit points (they are ~1200 mm apart).
    px, py = min(300.0, 900.0 / (cols - 1)), 250.0
    rough = pc.Params(D=1250.0, ox=140.0, oy=-1050.0)  # tape-measure values in config.yaml
    true_geom = pc.Params(D=1203.7, ox=148.2, oy=-1012.5, theta=0.012, a=[1.0123, 0.9917],
                          b=[60.0, -50.0] if args.quadratic else [0.0, 0.0])
    ref = (0.0, (rows - 1) * py)  # top-left grid point
    grid = pc.grid_points(cols, rows, px, py)
    rng = random.Random(7)

    # The physical machine: cord length as a function of absolute spool
    # rotation u.  The firmware sees m = u + offset, where the offset depends
    # on where the motors were at power-up.
    truth = replace(true_geom, c=[650.0, 980.0])

    def boot_offset(model, pen):
        """Firmware motor minus physical motor after a power-up with the pen at
        `pen` (the firmware assumes the pen is at ref)."""
        m_boot = pc.inverse(model, *ref)
        u = pc.inverse(truth, *pen)
        return (m_boot[0] - u[0], m_boot[1] - u[1])

    work = tempfile.mkdtemp(prefix="polargraph_sim_")
    os.makedirs(os.path.join(work, "native_localfs"))
    os.makedirs(os.path.join(work, "native_sd"))
    with open(os.path.join(work, "native_localfs", "config.yaml"), "w") as fh:
        fh.write(CONFIG.format(D=rough.D, ox=rough.ox, oy=rough.oy, cols=cols, rows=rows, px=px, py=py))
    log = open(os.path.join(work, "sim.log"), "w")
    print(f"work directory: {work}")

    test_pts = [((cols - 1) * px * i / 4, (rows - 1) * py * j / 4) for i in range(5) for j in range(5)]
    test_pts = [(round(x, 3), round(y, 3)) for x, y in test_pts]

    sim = None
    try:
        # ---------------- Session 1: calibrate ----------------
        print("Session 1: first calibration")
        sim = Sim(args.program, work, log)
        off = boot_offset(rough, ref)

        sim.must("G90G0X100Y100")  # rejected: not referenced
        time.sleep(0.5)
        check(sim.state()[0] == "Alarm", "drawing before referencing raises an alarm")
        sim.reset()
        check(sim.state()[0] == "Idle", "reset clears it")

        sim.must("$Cal/Start")
        for n, (gx, gy) in enumerate(grid, start=1):
            sim.must("$Cal/Goto")
            sim.wait_idle()
            # Operator fine-aligns the pen on the true grid point.
            target = (gx + rng.gauss(0, args.noise), gy + rng.gauss(0, args.noise))
            u = pc.inverse(truth, *target)
            m_star = (u[0] + off[0], u[1] + off[1])
            jog_motors_to(sim, rough, m_star, feed=500)
            sim.must("$Cal/Record")
        m = sim.motors()
        check(abs(m[0] - m_star[0]) < 0.02 and abs(m[1] - m_star[1]) < 0.02, "jogs land on the intended motor positions")

        out = sim.must("$Cal/Solve")
        print("    " + "\n    ".join(l for l in out if "RMS" in l or "ACCEPT" in l))
        check(any("ACCEPTED." in l for l in out), "firmware solve is accepted")
        fw_rms = float(re.search(r"RMS ([\d.]+) mm, max", "\n".join(out)).group(1))
        fw_n = int(re.search(r"(\d+)-parameter fit", "\n".join(out)).group(1))
        check(fw_n == (10 if args.quadratic else 8), f"auto mode picked the {fw_n}-parameter model")

        sim.must("$Cal/Export")
        samples = [(x, y, m0, m1) for _, x, y, m0, m1 in pc.read_csv(os.path.join(work, "native_localfs", "polargraph_cal.csv"))]
        check(len(samples) == len(grid), "export wrote every point")
        py_res = pc.solve(samples, rough, "auto", 1.0)
        check(abs(py_res["rms"] - fw_rms) < 0.002, f"Python reference RMS {py_res['rms']:.4f} matches firmware {fw_rms:.4f}")

        sim.must("$Cal/Apply")
        fitted = None
        show = sim.must("$Cal/Show")
        check(any("Polargraph: referenced" in l for l in show), "position is referenced after Apply")
        vals = dict(re.findall(r"(\w+): ([-\d.]+)", " ".join(show)))
        fitted = pc.Params(D=float(vals["anchor_distance_mm"]), ox=float(vals["origin_x_mm"]), oy=float(vals["origin_y_mm"]),
                           theta=math.radians(float(vals["rotation_deg"])),
                           c=[float(vals["left_c_mm"]), float(vals["right_c_mm"])],
                           a=[float(vals["left_a"]), float(vals["right_a"])],
                           b=[float(vals["left_b"]), float(vals["right_b"])])
        _, sx, sy = sim.state()
        m = sim.motors()
        tx, ty = pc.forward(truth, m[0] - off[0], m[1] - off[1])
        check(math.hypot(sx - tx, sy - ty) < 0.6, "reported position matches the true pen after Apply")

        worst = accuracy(sim, truth, test_pts, "after calibration", off)
        check(worst < 0.8, "pen accuracy over the work area < 0.8 mm")

        sim.must(f"G90G1X{(cols - 1) * px + 100}Y100F3000")  # outside the work area
        time.sleep(0.5)
        check(sim.state()[0] == "Alarm", "moves outside the work area are refused")
        sim.reset()
        sim.must("G90G0X300Y250")
        sim.must("G2X300Y250I100J0F3000")  # full circle inside the area
        sim.must("G4P0.01")
        sim.wait_idle()
        check(sim.state()[0] == "Idle", "arc inside the work area runs")
        sim.must("G2X300Y250I-350J0F3000")  # full circle leaving the area
        time.sleep(0.5)
        check(sim.state()[0] == "Alarm", "arc leaving the work area is refused")
        sim.reset()

        sim.must("$Cal/Save")
        sim.close()
        off1 = off
        cfg = open(os.path.join(work, "native_localfs", "config.yaml")).read()
        check(os.path.exists(os.path.join(work, "native_localfs", "config.yaml.bak")), "Save keeps a .bak")
        check(f"left_a: {fitted.a[0]:.6f}" in cfg, "Save wrote the fitted parameters")

        # ---------------- Session 2: power cycle + quick reference ----------------
        print("Session 2: power-up with the pen 30 mm off the reference point")
        sim = Sim(args.program, work, log)
        show = sim.must("$Cal/Show")
        check(any(f"left_a: {fitted.a[0]:.6f}" in l for l in show), "saved parameters are loaded at boot")
        off = boot_offset(fitted, (ref[0] + 25.0, ref[1] - 18.0))
        sim.must("G90G1X100Y100F3000")
        time.sleep(0.5)
        check(sim.state()[0] == "Alarm", "drawing refused until referenced")
        sim.reset()
        # Operator jogs until the true pen is on the reference mark, then $Cal/Ref.
        u = pc.inverse(truth, ref[0] + rng.gauss(0, args.noise), ref[1] + rng.gauss(0, args.noise))
        jog_motors_to(sim, fitted, (u[0] + off[0], u[1] + off[1]))
        before = sim.motors()
        sim.must("$Cal/Ref")
        after = sim.motors()
        # $Cal/Ref re-numbers the motor positions; the cords did not move.
        off = (off[0] + after[0] - before[0], off[1] + after[1] - before[1])
        _, sx, sy = sim.state()
        check(math.hypot(sx - ref[0], sy - ref[1]) < 0.05, "position reads the reference point after $Cal/Ref")
        worst = accuracy(sim, truth, test_pts, "after $Cal/Ref", off)
        check(worst < 1.0, "pen accuracy after the quick reference < 1.0 mm")

        # ---------------- Re-solve from the exported data ----------------
        sim.must("$Cal/Import")
        out = sim.must("$Cal/Solve")
        rms2 = float(re.search(r"RMS ([\d.]+) mm, max", "\n".join(out)).group(1))
        check(abs(rms2 - fw_rms) < 0.002, "imported data re-solves to the same RMS")
        out = sim.must("$Cal/Solve=10")
        check(any("10-parameter fit" in l for l in out), "$Cal/Solve=10 fits the quadratic model")

        # A badly aligned point: re-record #5 with explicit motor values 6 mm off.
        # (the imported data is in session 1's motor frame)
        bad = pc.inverse(truth, grid[4][0] + 4.5, grid[4][1] - 4.0)
        bad = (bad[0] + off1[0], bad[1] + off1[1])
        sim.must(f"$Cal/Record=5,{bad[0]:.4f},{bad[1]:.4f}")
        mode = "10" if args.quadratic else "8"
        out = sim.must(f"$Cal/Solve={mode}")
        text = "\n".join(out)
        check("NOT ACCEPTED" in text and "Point #5" in text, "a misaligned point is rejected and named")
        sim.must("$Cal/Delete=5")
        out = sim.must(f"$Cal/Solve={mode}")
        check(any("ACCEPTED." in l for l in out), "deleting it makes the fit acceptable again")
        ok, out = sim.cmd("$Cal/Apply")
        check(not any("position is referenced" in l for l in out), "applying imported data does not claim a reference")
        show = sim.must("$Cal/Show")
        check(any("NOT referenced" in l for l in show), "imported data leaves the machine unreferenced until $Cal/Ref")

        sim.must("$Cal/Ref=300,250")
        _, sx, sy = sim.state()
        check(abs(sx - 300) < 0.05 and abs(sy - 250) < 0.05, "$Cal/Ref=x,y sets that position")
        ok, _ = sim.cmd("$Cal/Goto=99")
        check(not ok, "$Cal/Goto rejects a bad point number")

        # ---------------- $Cal/Json and $Cal/Setup (the web page's interface) ----------------
        print("$Cal/Json and $Cal/Setup")

        def info():
            lines = [l for l in sim.must("$Cal/Json") if l.startswith("{")]
            assert len(lines) == 1, lines
            return json.loads(lines[0])

        j = info()
        check(j["polargraph"] and j["referenced"] and j["grid"]["cols"] == cols and j["grid"]["rows"] == rows,
              "$Cal/Json reports the grid and the reference state")
        check(j["result"] is None, "an applied solution is not reported again")
        sim.must("$Cal/Import")
        sim.must(f"$Cal/Solve={mode}")
        j = info()
        check(j["imported"] and j["result"] and j["result"]["accepted"] and
              [e[0] for e in j["result"]["errors"]] == [p[0] for p in j["points"]],
              "$Cal/Json carries the solve with a residual per point")
        before = j
        for bad, why in [("cols=1", "a 1-column grid"), ("cols=3.5", "a fractional column count"),
                         ("bogus=1", "an unknown key"), ("pitch_x=2000", "an area reaching past the exit points"),
                         ("margin=-3", "a negative margin")]:
            ok, _ = sim.cmd("$Cal/Setup=" + bad)
            check(not ok, f"$Cal/Setup rejects {why}")
        j = info()
        check(j["grid"] == before["grid"] and j["params"] == before["params"] and j["margin"] == before["margin"],
              "a rejected $Cal/Setup changes nothing")
        sim.must("$Cal/Setup=margin=20")
        j = info()
        check(j["margin"] == 20 and j["area"][0] == -20 and j["referenced"],
              "changing only the margin keeps the reference")
        sim.must(f"$Cal/Setup=D={j['params']['D'] + 10:.3f}")
        j = info()
        check(not j["referenced"], "changing the model drops the reference")
        sim.must("$Cal/Setup=cols=4,rows=4,pitch_x=150,pitch_y=125")
        j = info()
        check(j["grid"]["cols"] == 4 and j["grid"]["rows"] == 4 and not j["points"],
              "a new grid clears the collected points")
        check(abs(j["ref"][0]) < 1e-6 and abs(j["ref"][1] - 3 * 125) < 1e-6,
              "the reference point follows the new top-left corner")
        sim.close()
        print("ALL PASSED")
    finally:
        if sim:
            sim.close()  # a failed check must not leave it holding the ports
        log.close()
        if not args.keep:
            shutil.rmtree(work, ignore_errors=True)


if __name__ == "__main__":
    main()
