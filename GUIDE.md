# Guide: use it, tune it, make your own moves

This page is for someone opening the repo for the first time. It uses the two flips from the README, **Backflip 2** (`backflip2`) and the **Side flip** (`sideflip`, mirrored in `sideflip_right`). It goes from installing to flipping your own robot, then to tuning a flip and building your own moves, including a **pre-movement before the flip** and **what the reference pose is**. The deeper "why" lives in [`docs/`](docs). This page is the "how".

**Contents**

1. [Install and check](#1-install-and-check)
2. [Five minutes in the simulator](#2-five-minutes-in-the-simulator)
3. [How a table works](#3-how-a-table-works)
4. [Flip the real robot](#4-flip-the-real-robot)
5. [Tune a flip](#5-tune-a-flip)
6. [Your own moves: pre-movements and the reference pose](#6-your-own-moves-pre-movements-and-the-reference-pose)
7. [Troubleshooting](#7-troubleshooting)

---

## 1. Install and check

```bash
git clone https://github.com/Bariest/minipupper-backflip && cd minipupper-backflip
python -m venv .venv && source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt
python -m pytest                                         # all tests should pass
```

You need Python 3.9 or newer. Videos also need `ffmpeg`. On a Linux machine without a screen, set `MUJOCO_GL=egl` before rendering.

## 2. Five minutes in the simulator

```bash
python scripts/simulate.py backflip2 --volts 13.8                    # the backflip, one robot model
python scripts/simulate.py sideflip --volts 13.8                     # the side flip (reports the roll)
python scripts/simulate.py backflip2 sideflip --volts 13.8 --robust  # both flips on 10 robot models
python scripts/simulate.py backflip2 --volts 13.8 --video bf2.mp4    # slow-motion video
python examples/quickstart.py                                        # sim vs a real flip, and a what-if edit
```

> **Why `--volts 13.8`?** The sim was fitted to 36 flips recorded before the servos were re-calibrated. The robot today, on Strong gains at about 12.2 V, turns about as far as the sim does at 13.8 V, so the sim's voltage works as a correction knob. Backflip 2 at the sim's default 12 V under-rotates. [docs/08](docs/08-making-flips.md) shows the comparison.

A line of output reads like this:

```
Backflip 2   fitted robot, 13.8 V, carpet: turned 248.3 deg at touchdown (2810 ms), flight 180 ms, apex  8.2 cm, first touch paws, LANDED upright
Side flip    fitted robot, 13.8 V, carpet: rolled 360.3 deg over its left side (peak 377.5), LANDED upright
```

| number | meaning | good values on Mini Pupper 4 |
|---|---|---|
| **turned at touchdown** | body rotation when the front paws touch the floor again | 240-300° (the rest is a roll over the front paws) |
| **first touch** | what hits the floor first | `paws` |
| **upright** | did it end standing | yes |
| **rocks back** (`overshoot`) | how far it sits back nose-up after landing | under ~10° |
| **rolled** (side flip) | how far it rolled about its long axis, and to which side | about 360° |

`--robust` runs 10 robot models: 6 servo models fitted to real flips, plus weaker, stronger, slower and grippier variants. **A table is only good if it works on all of them**, because your real robot is somewhere among them. Other options are `--volts 12.5` (battery) and `--floor carpet|table|grippy|slippery|soft`.

## 3. How a table works

A flip is a **table of poses** (keyframes) in [`presets/*.json`](presets). Here is Backflip 2, printed with `Preset.load("backflip2").table()` (right legs only, in degrees; the left legs mirror them):

```
frame  move  hold  |   FR thigh    FR knee   RR thigh    RR knee   (deg from stand)
    0  1000   500  |          0          0          0          0     stand          <- the reference
    1   600   300  |        -28        -69        -42        -22     crouch
    2    16    20  |        -45         19        -44        -14     front push
    3    20    52  |        -61          3        -72         -2     rear push
    4    61    41  |       -120       -136         55        117     tuck
    5    67   100  |       -109       -135        -74        -10     reach
    6    33    44  |         22        -12         69         36     catch
    7   109   162  |         45         -3         69         36     sink
    8   600   300  |          0          0          0          0     stand up
```

The side flip uses the same format. Its left and right legs do different things (that difference is what rolls the body), so read all 12 columns of [`presets/sideflip.json`](presets/sideflip.json). [docs/08](docs/08-making-flips.md) walks through it.

In the JSON:

* **`frames`** is 12 numbers per pose in **servo ticks relative to the reference pose** (1 tick = 0.3027°). Servo order is FR hip/thigh/knee, FL, RR, RL. The left legs use minus the right legs' values. The hips stay at 0.
* **`move_ms[f]`**: the servos ramp in a straight line to frame `f` in this time. Anything faster than the servo can go simply becomes "full speed".
* **`hold_ms[f]`**: then wait this long. Frame `f+1` starts `move × blend_pct / 100 + hold` after frame `f` starts. **The start times are what matter**, more than the ramp shapes.
* **`stand_ticks`**: the absolute stand of the robot the table was made on. It is used only in the sim and for checks.

### The reference pose (important)

Every frame is an offset from a **reference pose**. The player does not use fixed angles. When you press "flip", it **reads where the servos are right now and adds the offsets to that pose** (it "anchors"). Frame 0 is all zeros, so it means "stay where you are". Because of this, one table works on robots with slightly different calibrations.

It also means **the robot must be in its normal stand when the flip starts**. If it is crouched, every pose is crouched by the same amount. [Section 6](#6-your-own-moves-pre-movements-and-the-reference-pose) shows how to handle that on purpose.

In Python you can build frames in degrees instead of ticks:

```python
from backflip import Preset, pose, STAND
crouch = pose(front_thigh=-28, front_knee=-69, rear_thigh=-42, rear_knee=-22)   # right side; left mirrored
```

## 4. Flip the real robot

**Before every session:**

* The battery is charged (≥ 12 V under load). Each volt changes the rotation by about 15-25°, depending on the table.
* The floor is firm and not slippery: push the standing robot backwards by hand, and if the paws slide, use a rubber mat. Keep 1 m clear all round, with a cushion behind the robot the first time you try a new table. Never flip near a table edge.
* The robot is in its normal stand, with the **Strong** servo gains for the flip.

**Get the table into the firmware:**

```bash
python scripts/export_c.py backflip2 sideflip   # -> firmware/presets/backflip2.h, sideflip.h
```

`firmware/backflip_player.c` is a ~75-line player with no dependencies. Wire `bf_start()` to a button and `bf_tick()` to your 5 ms servo loop (see [`firmware/README.md`](firmware/README.md)). `bf_start()` refuses to play (`BF_ERR_RAIL`) if any joint would pass its end stop from the robot's current stand.

> If your firmware already stores flips as a reference row plus delta rows (MangDang's ESP32 firmware does: `REF`, `DELTA`, `MOVE`, `DELAY`, `BLEND`), the JSON maps over directly: `frames[1:]` are the `DELTA` rows (with a leading 0 for servo index 0), `move_ms` is `MOVE`, `hold_ms` is `DELAY`, and `blend_pct` is `BLEND`. The K7 presets already include the front-knee cap and a +6 ms landing shift on frame 5. MangDang's one-button flip firmware adds that +6 ms at run time to tables whose names start with "Backflip K7 405", so **give a table with extra frames a different name**, or the shift will be added again, on the wrong frame.

**Record and compare.** Log the robot's telemetry at 200 Hz (format: [`data/recordings/README.md`](data/recordings/README.md)), then:

```bash
python scripts/analyze_recording.py my_flip.csv --sim backflip2 --volts 13.8 --plot check.png
```

This measures the real flip the same way the sim does (turned at touchdown, rock-back, impacts, upright) and plots sim against real. Video helps too: [docs/07](docs/07-sim-to-real-landing.md#make-the-same-comparison-for-your-own-video) shows how to put your video next to the sim.

## 5. Tune a flip

### The loop

```
edit the table  ->  simulate --robust  ->  watch the video  ->  export  ->  flip + record  ->  analyze vs sim
      ^                                                                                          |
      +----------------------- (if sim and real disagree by > ~20 deg: re-fit the servo model) <-+
```

**Always check a change in the sim (`--robust`) before the robot tries it.** The simulator was fitted to 36 real flips, so it predicts a change's direction and size well. It is much cheaper to break a simulated robot.

### What to change for what you see

| what you see | most likely cause | what to change |
|---|---|---|
| Lands on its back or rear first, turns < ~240° | not enough spin | **Charge the battery first**: about 24° per volt, by far the biggest knob. Check the Strong gains and that the paws don't slip. Pose tweaks by hand only move it a few degrees (see the table below). For a real change, re-optimize at your voltage (`optimize.py --volts`). |
| Lands, then sits back 30-50° nose-up | too much spin left at landing (strong battery) | Re-tune only the landing (frames 5-7) with `--objective landing`. See below and [docs/07](docs/07-sim-to-real-landing.md), which is how K7 405 L2 was made |
| Side flip comes down nose-first, on the display | the front and rear pushes are out of balance | A weaker rear push gives less nose-down. Change the rear legs in the push frames a little at a time ([docs/08](docs/08-making-flips.md)). |
| Front paws miss, it lands on its chest | reach (frame 5) too late or too short | the timing of frames 4-5 and the front-thigh reach in frame 5 |
| Comes down twisted (rolled 20-80°) | left and right rear legs don't push identically | Calibrate first, so left and right are true mirror images. Only then give one side a head start (S7: rear-left thigh +60 ticks). |
| Weak on grippy rubber shoes | the shoes stall the rear swing | a shoe table (`s3`) |
| Refuses: `BF_ERR_RAIL` / "anchoring hit a joint rail" | a servo horn is mounted a spline off | Re-seat the horn so the stand is near the servo's centre. `Preset.cap_front_knees()` limits the front-knee fold. |

### By hand

Edit the JSON, or do it in Python:

```python
from backflip import Preset, ENSEMBLE, ENSEMBLE_FLOORS, simulate

flip = Preset.load("backflip2")
mine = flip.copy("my flip")
mine.frames[3][7]  -= 17          # frame 3, servo 8 (RR thigh): 5 deg more rear push
mine.frames[3][10] += 17          # ... and its mirror (RL thigh)
mine.hold_ms[2] += 5              # front push held 5 ms longer

for p in (flip, mine):
    ms = [simulate(p, sm.at(13.8), fl).metrics for sm, fl in zip(ENSEMBLE, ENSEMBLE_FLOORS)]
    print(p.name, [round(m["rot_td"]) for m in ms], sum(m["upright"] for m in ms), "/ 6 upright")
mine.save("presets/my_flip.json")
```

Change one thing at a time, keep left and right mirrored (`backflip.keyframes.mirror_check(p)` should be 0), and test at the sim voltage that matches your robot (`.at(13.8)` for a robot at about 12.2 V).

How much small edits actually do (Backflip 2, 6 fitted models, sim 13.8 V):

| change | turned at touchdown (mean) | paws first | upright | note |
|---|---|---|---|---|
| none | 258.0° | 5 / 6 | 6 / 6 | |
| frame 3: rear thighs 5° further (−17 ticks) | 260.4° | 5 / 6 | 6 / 6 | the servos are already near full speed, so a bigger pose adds little spin |
| frame 3: rear thighs 5° less | 253.7° | 5 / 6 | 5 / 6 | |
| frame 2 (front push) held 10 ms longer | 249.9° | 5 / 6 | 6 / 6 | |
| frame 2 held 10 ms shorter | 255.3° | 5 / 6 | 4 / 6 | more spin, but fewer landings |
| battery −1 V (sim 12.8 V) | 240.5° | 6 / 6 | 4 / 6 | under-rotates and falls back |
| battery +1 V (sim 14.8 V) | 271.6° | 3 / 6 | 6 / 6 | rocks back up to 27° |

So poses are not the lever for more spin; voltage is (about 15° per volt here, 24° on the K7 tables in [docs/05](docs/05-real-robot.md#battery-voltage-is-the-biggest-knob)). Timing trades rotation against the landing, which is a trade the optimizer handles better than hand edits. Hand edits are best for shaping a move (a different reach, a deeper sink, a pre-movement).

### With the optimizer (CMA-ES)

```bash
# the whole flip: poses and timing in a small box around the table, 10 robot models
python scripts/optimize.py backflip2 --volts 13.8 --gens 30 --out presets/my_flip_opt.json

# the landing only (the push stays exactly as it is), across battery voltages - how K7 405 L2 was made
python scripts/optimize.py k7_405 --objective landing --frames 5 6 7 --timing-frames 4 5 6 7 \
       --volts 12 12.5 13 13.5 --range 60 --rear-range 80 --gens 40 --out presets/my_landing.json
```

* `--frames` / `--timing-frames` choose which frames may change. Use them to protect the parts that already work on the robot.
* `--range` / `--rear-range` set the search box in ticks (front / rear legs).
* About 10 minutes on 2 cores for 30 generations. Use `--jobs` for more cores.
* The result is good *in the sim*. Its description says "Not yet tried on the real robot" until you have tried it. Fly it with a cushion behind the robot.

[docs/04](docs/04-trajectory-optimization.md) explains the score. If your real flips keep landing 20°+ away from the sim, re-fit the servo model to your own recordings with `scripts/fit_servo_model.py` ([docs/03](docs/03-simulation.md), [docs/06](docs/06-port-to-your-robot.md)).

## 6. Your own moves: pre-movements and the reference pose

Say you want the robot to **do something before the flip**: a bow, a little bounce, a look around. There are three ways, depending on where the pre-movement lives.

### A. Put the pre-movement inside the table (recommended)

Insert the frames after frame 0 (the stand) and before the crouch. The player anchors to the stand once and plays everything as one move:

```python
from backflip import Preset, pose, STAND

flip = Preset.load("backflip2")
bow = pose(front_thigh=-30, front_knee=-70)                      # front legs fold: nose down
mine = flip.insert(1, [bow, STAND], move_ms=[400, 300], hold_ms=[400, 300], name="Backflip 2 + bow")
print(mine.table())
mine.save("presets/backflip2_bow.json")
```

`examples/premove.py` does exactly this, checks it in the sim, and saves it:

```bash
python examples/premove.py presets/backflip2_bow.json
python scripts/simulate.py presets/backflip2_bow.json --volts 13.8 --robust
python scripts/export_c.py presets/backflip2_bow.json
```

**The one rule: keep the crouch's own 600 ms move + 300 ms hold after your pre-movement.** That pause lets the body come to rest, so the push always starts the same way. In the sim (6 fitted models):

| before the flip | turned at touchdown | upright | paws first |
|---|---|---|---|
| nothing (Backflip 2, 13.8 V) | 245-275° | 6 / 6 | 5 / 6 |
| a bow, back to the stand, then the normal crouch (Backflip 2) | 245-275° | 6 / 6 | 5 / 6 |
| a fast double pump, then the normal crouch (Backflip 2) | 245-275° | 6 / 6 | 4 / 6 |
| a fast pump straight into a rushed crouch, 150 + 30 ms (Backflip 2) | 239-272° | 6 / 6 | 5 / 6 |
| **the same rushed crouch on K7 405 L2 (12.5 V)** | **0-254°** | **2 / 6** | **1 / 6** |

Pre-movements are harmless as long as the robot gets its settle time. Backflip 2 happens to survive a rushed crouch in the sim, but K7 405 L2 does not, so keep the pause anyway.

Also:

* **Frame numbers shift.** After inserting 2 frames, the flip's frames 5-7 become 7-9. Pass the new numbers to `optimize.py --frames`, and leave your pre-movement out of `--frames` so the optimizer doesn't change it.
* Check that it fits the servos: `mine.rail_check([511] * 12)` must be empty. `mine.cap_front_knees()` keeps the front knees within 142°.
* `backflip_player.c` has no frame limit. Some firmware players have one (one MangDang ESP32 build allows 32 frames), so check yours.

### B. Poses you set on the robot by hand ("teach")

If you'd rather pose the robot than type numbers, read the 12 absolute servo positions (ticks 0-1023) in each pose, from your firmware's teach or servo-studio mode. Read the stand the same way, and build the table from those:

```python
stand = [425, 514, 658, 495, 507, 367, 504, 590, 455, 499, 512, 603]   # read in the normal stand
poses = [bow_ticks, stand]          # bow_ticks: the 12 readings in your bow; then back to the stand
taught = Preset.from_absolute("my taught move", stand, poses, move_ms=[400, 300], hold_ms=[400, 300])
```

The **stand you read is the reference**: every frame is stored as "pose − stand". The table then plays correctly on any robot standing in its own stand. To put a taught pre-movement in front of a flip, take its frames and `insert` them (method A).

### C. The flip starts from another pose (a different reference)

Sometimes the pre-movement is a **separate** move, for example a "get ready" button that leaves the robot crouched, followed by the flip button. The player then anchors to the **crouch**, not the stand, and every pose ends up crouched twice over. Fix it by re-referencing the table to the pose the robot will be in:

```python
from backflip import Preset

flip = Preset.load("backflip2")
crouch_abs = [s + d for s, d in zip(flip.stand_ticks, flip.frames[1])]   # the pose the robot will be in
from_crouch = flip.rebase(crouch_abs, name="Backflip 2 from the crouch")
# same absolute poses: frame 1 (the crouch) is now all zeros, frame 0 ramps back to the old stand
```

`rebase` keeps every pose in the same absolute position and only changes what the numbers are measured from. A pose read in this way only matches when the robot's calibration matches `stand_ticks`, so **A is the safer choice**. Use C only when the two moves really have to be separate.

### Moves that aren't flips

The same table format, player and simulator work for any keyframe move: a jump, a dance, a stretch. The flip-specific numbers (turned at touchdown, paws first, upright) don't mean much for those. Look at the video (`--video`) and at the time series in `simulate(p)`: `.pitch`, `.roll`, `.z`, `.x`, `.feet`, `.accel_g`, `.torque`.

## 7. Troubleshooting

| problem | fix |
|---|---|
| `mujoco` errors when rendering, on Linux without a screen | `export MUJOCO_GL=egl` |
| Backflip 2 under-rotates in the sim at the default 12 V | Expected. Use `--volts 13.8`, which matches a real robot at about 12.2 V ([section 2](#2-five-minutes-in-the-simulator)). |
| The sim says great, the robot under-rotates | Check the battery under load and the Strong gains. Then record and re-fit the servo model to your robot. |
| Every flip is ~20° short or long compared with the sim | The servo model doesn't match your servos. Fit it (`scripts/fit_servo_model.py`) to 3-10 of your recordings. |
| `BF_ERR_RAIL` on the robot | See "Refuses" in [section 5](#what-to-change-for-what-you-see). Check your own tables with `rail_check` against your stand. |
| The robot was crouched when the flip started and it went badly | It anchored to the crouch. Start from the stand, or use [method C](#c-the-flip-starts-from-another-pose-a-different-reference). |
| You changed a table and the C header didn't change | Run `python scripts/export_c.py <table>` again and rebuild the firmware. |

**Read next:** [docs/08](docs/08-making-flips.md) shows how Backflip 2 and the side flip were made, start to finish. [docs/01](docs/01-how-a-backflip-works.md) covers the physics, [docs/02](docs/02-keyframe-flip.md) the table and the player, [docs/03](docs/03-simulation.md) the simulator and servo fit, [docs/04](docs/04-trajectory-optimization.md) the optimizer, [docs/05](docs/05-real-robot.md) lessons from 36 real flips, [docs/06](docs/06-port-to-your-robot.md) porting to another robot, and [docs/07](docs/07-sim-to-real-landing.md) how the landing was fixed.

Found something? Open an issue with the **Flip report** template, and attach your recording if you have one ([CONTRIBUTING.md](CONTRIBUTING.md)).
