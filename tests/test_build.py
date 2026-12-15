"""The table-building helpers: pose(), Preset.insert(), Preset.from_absolute(), Preset.rebase()."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from backflip import STAND, Preset, pose  # noqa: E402


def test_pose_mirrors_and_matches_the_crouch():
    p = pose(front_thigh=-31, front_knee=-74, rear_thigh=-46, rear_knee=-12)
    crouch = Preset.load("k7_405_l2").frames[1]
    assert max(abs(a - b) for a, b in zip(p, crouch)) <= 2          # degrees round to ~1 tick
    assert p[4] == -p[1] and p[5] == -p[2] and p[10] == -p[7] and p[11] == -p[8]


def test_insert_keeps_the_flip():
    flip = Preset.load("k7_405_l2")
    q = flip.insert(1, [pose(front_thigh=-30, front_knee=-70), STAND], [400, 300], [300, 300], name="bow first")
    assert q.n == flip.n + 2 and q.name == "bow first" and flip.n == 9          # the original is untouched
    assert q.frames[3:] == flip.frames[1:]
    assert q.move_ms[3:] == flip.move_ms[1:] and q.hold_ms[3:] == flip.hold_ms[1:]
    assert q.duration_ms() == flip.duration_ms() + 400 + 300 + 300 + 300


def test_from_absolute_round_trip():
    flip = Preset.load("k7_405_l2")
    st = flip.stand_ticks
    poses = [[st[i] + f[i] for i in range(12)] for f in flip.frames[1:]]
    q = Preset.from_absolute("taught", st, poses, flip.move_ms[1:], flip.hold_ms[1:])
    assert q.frames == flip.frames and q.move_ms == flip.move_ms and q.hold_ms == flip.hold_ms


def test_rebase_keeps_the_absolute_poses():
    flip = Preset.load("k7_405_l2")
    crouch_abs = [flip.stand_ticks[i] + flip.frames[1][i] for i in range(12)]
    q = flip.rebase(crouch_abs)
    old = np.array(flip.stand_ticks) + np.array(flip.frames)
    new = np.array(q.stand_ticks) + np.array(q.frames)
    assert np.array_equal(old, new)
    assert q.frames[1] == [0] * 12                                     # the crouch IS the new reference
