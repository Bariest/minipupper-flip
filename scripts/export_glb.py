"""Simulate flips and save them as animated 3D models (.glb) for Blender, 3D Viewer, three.js, Unity, ...

    python scripts/export_glb.py                              # K7 405 g, L2 and L3 -> media/glb/
    python scripts/export_glb.py k7_405_l2 --no-display       # without the display
    python scripts/export_glb.py k7_405 --slow 4              # the animation plays 4x slower

By default the flips run on the servo model that matches the real flips filmed on 2026-11-11 (ENSEMBLE[2] at
12.5 V, docs/07): K7 405 g sits back nose-up after the landing, L2 lands level.
"""
import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backflip import ENSEMBLE, ENSEMBLE_FLOORS, FITTED, Floor, Preset, Robot, simulate  # noqa: E402
from backflip.gltf import export_glb  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("tables", nargs="*", default=["k7_405", "k7_405_l2", "k7_405_l3"])
    ap.add_argument("--volts", type=float, default=12.5)
    ap.add_argument("--model", type=int, default=2, help="ENSEMBLE index (0-5), or -1 for FITTED")
    ap.add_argument("--no-display", action="store_true", help="the robot without its display")
    ap.add_argument("--slow", type=float, default=1.0, help="play the animation this many times slower")
    ap.add_argument("--every", type=int, default=1, help="keep every n-th 5 ms sample (smaller file)")
    ap.add_argument("--out", default=str(ROOT / "media" / "glb"))
    a = ap.parse_args()
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    servo, floor = (FITTED, Floor()) if a.model < 0 else (ENSEMBLE[a.model], ENSEMBLE_FLOORS[a.model])
    for t in a.tables:
        p = Preset.load(t)
        rb = Robot(display=not a.no_display, screen_contact=True)   # the display is solid: it can hit the floor
        r = simulate(p, servo.at(a.volts), floor, rb)
        stem = Path(t).stem + ("_no_display" if a.no_display else "") + (f"_slow{a.slow:g}x" if a.slow != 1 else "")
        f = export_glb(rb, r, out / f"{stem}.glb", name=p.name, every=a.every, slow=a.slow)
        print(f"{p.name}: {r.summary()}\n  -> {f} ({f.stat().st_size / 1e6:.1f} MB, {r.t[-1] - r.t[0]:.1f} s)")


if __name__ == "__main__":
    main()
