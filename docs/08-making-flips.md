# 8. How to make a flip: the backflip and the side flip

<p align="center">
  <img src="figures/backflip_sim2real.gif" width="820" alt="Backflip 2: the real robot next to the simulator, synced at take-off"><br>
  <img src="figures/sideflip_sim2real.gif" width="820" alt="Side flip: the real robot next to the simulator, synced at take-off">
</p>

A flip on this robot is a **keyframe table**: 7-9 poses, each with a move time and a hold time, played open-loop by the firmware. Making a new flip means finding a table that the real robot lands. This page shows how the two flips on the robot's buttons were made, and what the method is.

## The method

```mermaid
flowchart LR
    A["1. A first table<br/>hand-made, or a shape<br/>searched in the sim"] --> B["2. A simulator fitted<br/>to recordings of<br/>the real robot"]
    B --> C["3. Optimize in the sim<br/>on many robot models<br/>at once"]
    C --> D["4. Play it on the robot,<br/>record IMU + servos<br/>at 200 Hz"]
    D -- "real matches sim" --> E["5. Firmware table"]
    D -- "they disagree" --> F["Refit the sim, or tune<br/>on the robot: one<br/>change per try"]
    F --> C
```

1. **A first table.** Either someone poses the robot by hand (Backflip 2), or the simulator searches a shape you describe (the side flip). The shape is the order of the pushes: which legs extend, in which frame, and roughly how far.
2. **A simulator fitted to the robot.** The MuJoCo model's servo (stall torque, back-EMF, gains, ~40 ms latency) is fitted to recordings of real flips ([section 3](03-simulation.md)). Several fits explain the recordings about equally well, so all of them are kept as an *ensemble*.
3. **Optimize in the sim, robustly.** CMA-ES changes the poses and timings and scores the flip on every model in the ensemble, at several battery voltages and floor grips: `0.6 × mean + 0.4 × worst` ([section 4](04-trajectory-optimization.md)). A table that only works on one model loses.
4. **Test on the robot, with a recording.** The firmware logs the IMU and all 12 servos (position, current) at 200 Hz for every flip. The recording is measured the same way as the sim: rotation at touchdown, spin rate, time in the air, tilt.
5. **Close the loop.** When the robot and the sim agree, the table goes into the firmware (`python scripts/export_c.py`). When they disagree, either the recordings go back into the fit (step 2), or the last part of the tuning is done on the robot itself, changing one thing per button and recording each try.

### Fitted, not hard-coded

A common picture of sim-to-real is "build the simulator, optimize in it, play the result". This work differs in four places:

| | One-shot sim-to-real | What was done here |
|---|---|---|
| The sim | set up once by hand | **fitted** to real recordings, and fitted again when new recordings disagree |
| The robot in the sim | one model | an **ensemble** of fitted models, plus battery voltage and floor grip spreads |
| The optimizer | finds the best table for the sim | finds a table that works on **all** the models (mean and worst case) |
| The last step | the optimized table is the result | the robot has the last word: when the sim is wrong, the table is tuned on the robot from recordings |

The battery voltage in the sim is a **correction knob**, not the real battery. The real robot runs at up to 12.3 V, but it spins like the sim set to about 13-14.5 V. Before trusting any sim result, measure the rotation speed of a real flip and set the sim's voltage so the two match.

## Backflip 2

| | |
|---|---|
| table | [`presets/backflip2.json`](../presets/backflip2.json), 9 frames, the **Backflip** button in the firmware |
| made by | a Mini Pupper maker, by hand, in a keyframe tool that takes each paw's position (forward / back and height in mm from the hip) |
| converted | paw positions → servo ticks with the leg's inverse kinematics |
| real robot | lands paws first on **Strong** servo gains, 12 V |
| sim (10 models) | upright 4 / 10 at 12.3 V, 9 / 10 at 13.8 V, 10 / 10 at 14.5 V (the voltage correction above) |

Its shape is the classic one ([section 2](02-keyframe-flip.md)): crouch, front push, rear push, a big tuck that swings the legs over the body, reach, catch, stand. Here the sim was used only to **check** a hand-made table and to understand it, not to make it.

```bash
python scripts/simulate.py backflip2 --volts 13.8 --robust
python scripts/simulate.py backflip2 --volts 13.8 --video backflip2.mp4
```

## Side flip

| | |
|---|---|
| tables | [`presets/sideflip.json`](../presets/sideflip.json) (over the left side) and [`presets/sideflip_right.json`](../presets/sideflip_right.json) (the mirror), the two **Side flip** buttons |
| made by | the simulator: a CMA-ES search, then tested and tuned on the robot |
| real robot | the original landed 8 of 11 in one session before the servo recalibration (3 over-rolled to ~520°), and lands after it |
| sim (10 models) | upright 10 / 10 at 12.3, 13.8 and 14.5 V, both sides |

### 1. The shape

A side flip rolls about the body's long axis instead of pitching. The legs push in two beats, one side after the other:

| frame | what the legs do |
|---|---|
| crouch | all four legs bend; the hips turn slightly in |
| push 1 | the **right** legs extend and push; the left legs fold: the body rolls onto its left side |
| push 2 | the **left** legs extend now and push off the floor; the right legs tuck |
| tuck | all legs folded: the roll speeds up in the air |
| reach | the hips spread the legs wide, ready for the floor |
| kick | the legs finish the roll from the side and catch the landing |
| stand | back to the stand |

### 2. The search

The search did not move servo angles directly. Each frame was described by **paw positions** (forward / back, height, hip angle) for the pushing side and the folding side, plus the move and hold times: 28 numbers in all. Inverse kinematics turns them into servo ticks, so every candidate is a pose the legs can reach.

CMA-ES scored each candidate on 24 sim cases (the 6 fitted servo models at 4 battery voltages from 11.3 to 14.5 V, spread over 4 floors): a full 360° roll, upright at the end, no overshoot past ~375°, no body or display contact. On a wider check afterwards (6 models × 4 floors × 4 voltages, 96 cases) the chosen table lands in 91.

### 3. The robot, and where the sim was wrong

The first real tries landed 3 of 4. Then three things happened that the sim did not predict:

* **A re-optimized version did not turn over at all** on the robot (under 40° of roll), although the sim said it was better. It was dropped; the robot keeps the first table.
* **Sometimes it over-rolled** to ~520°. The 200 Hz recordings showed why: the body also **pitches nose-down** while it rolls, 190-270°/s, and lands with the nose 44-46° down (that is also how the display hits the floor). The sim showed almost no pitch (under 11°), so it could not be fixed in the sim.
* So the last step was **tuned on the robot**, one change per button, recording every try:

| change (tried on the robot) | nose-down at touchdown | landed |
|---|---|---|
| original | 44-46° | 8 / 11 |
| front legs push 3-9 mm shorter (T3, T6, T9) | 60-73° | 1 / 7 |
| rear legs push 3-9 mm shorter (R3, R6, R9) | R3 51°, R6 38°, R9 35° | 8 / 8 |

The rear push was lifting the tail: pushing less with the rear legs removes part of the twist. [`presets/sideflip_r9.json`](../presets/sideflip_r9.json) is that table. Note that the sim still disagrees: it scores R9 *worse* (upright 7 / 10 at 13.8 V). That is the case the method's last step is for.

Later the sim was fitted to all the side-flip recordings. It then reproduced the size of the twist, but still got the direction of some changes wrong, so the recordings stayed the judge.

### 4. The other side

`sideflip_right.json` is the mirror: each right leg takes its left partner's values and vice versa, with all three joints negated (the left servos are mounted mirrored). In the sim it lands 10 / 10 like the original.

```bash
python scripts/simulate.py sideflip sideflip_right sideflip_r9 --volts 13.8 --robust
python scripts/simulate.py sideflip --video sideflip.mp4
```

## What does not work on this robot (yet)

The same method also said "no", and the recordings agreed. Both numbers below are from the real robot.

* **Front flip.** A table made in the sim did a full 360° there. On the robot, 4 tries all turned 170-180° and landed on the back: the body spun at 660-850°/s with ~0.2 s in the air. With the sim re-fitted to those recordings, no single-jump front flip got past 200-220°.
* **Spin jump** (a 180° turn about the vertical). On bare paws the take-off was clean at ~520°/s, but only ~0.25 s in the air: ~140° at touchdown. With rubber shoes the grip made the push uneven and it tumbled.

A quick budget before you start: **rotation at touchdown ≈ spin rate × time in the air + the turn already made at take-off** ([section 6](06-port-to-your-robot.md#0-can-it-flip-at-all)). If the recordings of a similar move cannot get there, no table will.

## Make your own

1. Write the shape as a table of frames: which legs push, in which order, and which fold ([section 2](02-keyframe-flip.md) for the format, [GUIDE.md](../GUIDE.md) for editing one).
2. Check it in the sim on all models: `python scripts/simulate.py my_flip.json --volts 13.8 --robust`.
3. Let CMA-ES tune it on the ensemble ([section 4](04-trajectory-optimization.md)).
4. Play it on the robot with recording on, and compare with the sim (`scripts/analyze_recording.py`).
5. Where they disagree, change one thing per try on the robot and keep the recordings: they are what the next fit learns from.
