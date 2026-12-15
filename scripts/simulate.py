"""Simulate a keyframe table and report the flip.

    python scripts/simulate.py k7_405                      # the fitted robot, 12 V, carpet
    python scripts/simulate.py k7_405 --robust             # on all 10 robot models the optimizer uses
    python scripts/simulate.py k7_405 s3 --volts 11.1      # several tables, a lower battery
    python scripts/simulate.py k7_405_l2 --floor table
    python scripts/simulate.py k7_405 --video k7.mp4       # slow-motion video (needs ffmpeg; or .gif)
    python scripts/simulate.py sideflip sideflip_right --volts 13.8 --robust   # side flips: reports the roll

A table whose name contains "side" is a side flip: it rolls about the body's long axis, so the report is the roll
(total turn and upright at the end), not the backflip's pitch metrics.
"""
import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backflip import FITTED, FLOORS, Preset, Robot, score, simulate  # noqa: E402
from backflip.optimize import describe, robust_set  # noqa: E402

import mujoco  # noqa: E402
import numpy as np  # noqa: E402


def roll_report(r):
    """side flip: total roll about the body's long (x) axis from the free joint's quaternions, and upright at the end"""
    q = r.qpos[:, 3:7]
    total, peak = 0.0, 0.0
    for a, b in zip(q[:-1], q[1:]):
        inv, d, w = np.zeros(4), np.zeros(4), np.zeros(3)
        mujoco.mju_negQuat(inv, a)
        mujoco.mju_mulQuat(d, inv, b)
        mujoco.mju_quat2Vel(w, d, 1.0)
        total += np.degrees(w[0])
        peak = max(peak, abs(total))
    up = r.metrics["upright_end"]
    ok = up > 0.85 and abs(abs(total) - 360.0) < 60.0
    side = "left" if total < 0 else "right"
    return ok, f"rolled {abs(total):5.1f} deg over its {side} side (peak {peak:5.1f}), {'LANDED upright' if ok else 'FELL'}"


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tables", nargs="+", help="preset names (presets/<name>.json) or .json files")
    ap.add_argument("--volts", type=float, default=12.0)
    ap.add_argument("--floor", default="carpet", choices=list(FLOORS))
    ap.add_argument("--robust", action="store_true", help="every robot model of the robust set")
    ap.add_argument("--video", help="write a side-by-side slow-motion video (.mp4 or .gif)")
    ap.add_argument("--slow", type=float, default=4.0)
    a = ap.parse_args()
    rb = Robot()
    results = []
    for name in a.tables:
        p = Preset.load(name)
        side = "side" in p.name.lower()
        if a.robust and side:
            rows = [roll_report(simulate(p, sm, fl, rb)) for sm, fl in robust_set(FITTED, a.volts)]
            print(f"{p.name:28s} upright on {sum(ok for ok, _ in rows)} / {len(rows)} robot models at {a.volts:g} V")
            for (sm, fl), (_, txt) in zip(robust_set(FITTED, a.volts), rows):
                print(f"   strength {sm.strength:4.2f} damping {sm.damping:3.1f} kp {sm.kp:3.1f} latency {sm.latency_ms:3.0f} ms "
                      f"floor grip {fl.friction:3.1f}: {txt}")
        elif a.robust:
            outs = [simulate(p, sm, fl, rb).metrics for sm, fl in robust_set(FITTED, a.volts)]
            print(f"{p.name:28s} {describe(outs)}")
            for (sm, fl), o in zip(robust_set(FITTED, a.volts), outs):
                print(f"   strength {sm.strength:4.2f} damping {sm.damping:3.1f} kp {sm.kp:3.1f} latency {sm.latency_ms:3.0f} ms "
                      f"speed cap {sm.slew_dps or '-':>4} floor grip {fl.friction:3.1f}: turned {o['rot_td']:5.1f} deg, "
                      f"{o['first_touch']:5s} first, {'upright' if o['upright'] else 'FELL'}   score {score(o):6.1f}")
        r = simulate(p, FITTED.at(a.volts), FLOORS[a.floor], rb)
        results.append((p, r))
        print(f"{p.name:28s} fitted robot, {a.volts:g} V, {a.floor}: {roll_report(r)[1] if side else r.summary()}")
    if a.video:
        os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
        from backflip import render
        render.video([r for _, r in results], [p.name for p, _ in results], a.video, slow=a.slow)
        print("wrote", a.video)


if __name__ == "__main__":
    main()
