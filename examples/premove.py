"""Add a pre-movement before the flip, check it in the simulator, save it and export it for the firmware.

    python examples/premove.py [out.json]      (default: my_flip_bow.json in the current folder)

The pre-movement goes INSIDE the table, after frame 0 (the stand) and before the crouch, so the firmware still
anchors to the stand and plays everything as one move.  Keep the crouch's own 600 ms move + 300 ms hold after it:
that pause is what lets the robot settle, so the push starts from rest whatever came before (see GUIDE.md).
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from backflip import ENSEMBLE, ENSEMBLE_FLOORS, STAND, Preset, pose, simulate  # noqa: E402

flip = Preset.load("backflip2")
VOLTS = 13.8    # the sim setting that matches a real robot at about 12.2 V

# A bow: front legs fold (nose down), hold, stand back up, then the flip's own crouch and push.
bow = pose(front_thigh=-30, front_knee=-70)
with_bow = flip.insert(1, [bow, STAND], move_ms=[400, 300], hold_ms=[400, 300], name="Backflip 2 + bow")

# What NOT to do: a fast pump straight into a rushed crouch (the body is still moving when the push starts).
rushed = flip.insert(1, [flip.frames[1], STAND], move_ms=[90, 90], hold_ms=[0, 0], name="pump + rushed crouch")
rushed.move_ms[3], rushed.hold_ms[3] = 150, 30

print(with_bow.table())
for p in (flip, with_bow, rushed):
    assert not p.rail_check([511] * 12), "a joint would pass its end stop"
    ms = [simulate(p, sm.at(VOLTS), fl).metrics for sm, fl in zip(ENSEMBLE, ENSEMBLE_FLOORS)]
    print(f"{p.name:24s} turned {min(m['rot_td'] for m in ms):3.0f}-{max(m['rot_td'] for m in ms):3.0f} deg, "
          f"upright {sum(m['upright'] for m in ms)}/6, paws first {sum(m['first_touch'] == 'paws' for m in ms)}/6")

out = Path(sys.argv[1] if len(sys.argv) > 1 else "my_flip_bow.json")
with_bow.description = "Backflip 2 with a bow before the crouch (examples/premove.py)."
with_bow.save(out)
print(f"wrote {out}  ->  python scripts/simulate.py {out} --volts 13.8 --robust  /  python scripts/export_c.py {out}")
