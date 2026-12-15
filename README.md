# Mini Pupper 4 flips: sim to real

[![tests](https://github.com/Bariest/minipupper-backflip/actions/workflows/tests.yml/badge.svg)](https://github.com/Bariest/minipupper-backflip/actions/workflows/tests.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.9+](https://img.shields.io/badge/python-3.9%2B-blue.svg)
![MuJoCo](https://img.shields.io/badge/sim-MuJoCo-orange.svg)
![Mini Pupper 4](https://img.shields.io/badge/robot-Mini%20Pupper%204-yellow.svg)

**A backflip and a side flip for a 405 g quadruped with stock hobby servos, and how to make flip movements like them.** Each flip is a short keyframe table played open-loop by the firmware. The tables are made and checked in a MuJoCo simulator fitted to recordings of the real robot, then tested on the robot with 200 Hz recordings that go back into the simulator.

<p align="center">
  <img src="docs/figures/backflip_sim2real.gif" width="820" alt="Backflip 2: the real robot next to the simulator"><br>
  <sub><b>Backflip</b> (<code>backflip2</code>): the real robot (left) and the simulator playing the same table (right), real speed, synced at take-off.</sub>
</p>
<p align="center">
  <img src="docs/figures/sideflip_sim2real.gif" width="820" alt="Side flip: the real robot next to the simulator"><br>
  <sub><b>Side flip</b> (<code>sideflip_right</code>): the real robot (left) and the simulator (right), real speed, synced at take-off.</sub>
</p>

| | Backflip | Side flip |
|---|---|---|
| table | [`backflip2`](presets/backflip2.json) · 9 frames | [`sideflip`](presets/sideflip.json), [`sideflip_right`](presets/sideflip_right.json) · 8 frames |
| made by | hand, by a Mini Pupper maker; checked in the sim | CMA-ES search in the sim; tuned on the robot |
| real robot | lands paws first (Strong servo gains, 12 V) | lands, left or right ([details](docs/08-making-flips.md#side-flip)) |
| sim, 10 robot models | upright 9 / 10 | upright 10 / 10 |

## How to make a flip

```mermaid
flowchart LR
    A["1. A first table<br/>hand-made, or a shape<br/>searched in the sim"] --> B["2. A simulator fitted<br/>to recordings of<br/>the real robot"]
    B --> C["3. Optimize in the sim<br/>on many robot models<br/>at once"]
    C --> D["4. Play it on the robot,<br/>record IMU + servos<br/>at 200 Hz"]
    D -- "real matches sim" --> E["5. Firmware table"]
    D -- "they disagree" --> F["Refit the sim, or tune<br/>on the robot: one<br/>change per try"]
    F --> C
```

1. **A first table.** 7-9 poses with move and hold times. Pose the robot by hand (the backflip), or describe the shape and let the simulator search it (the side flip: which legs push, in which order, which fold).
2. **A simulator fitted to the robot.** The servo model is fitted to real recordings, and several equally good fits are kept as an ensemble ([docs/03](docs/03-simulation.md)).
3. **Optimize on all the models at once.** CMA-ES scores every candidate on the whole ensemble, at several battery voltages and floors, so the table has to work on all of them ([docs/04](docs/04-trajectory-optimization.md)).
4. **Test on the robot with a recording.** The IMU and all 12 servos are logged at 200 Hz and measured the same way as the sim.
5. **Close the loop.** When the robot and the sim agree, export the table to the firmware. When they disagree, refit the sim, or tune the last step on the robot, one change per try.

**Fitted, not hard-coded.** The simulator is never set up once and trusted. It is fitted to recordings of the real robot and fitted again whenever the robot disagrees, the optimizer works on an *ensemble* of fitted robots rather than one, and the robot has the last word. The side flip shows why: the sim missed a nose-down twist, and the fix (the rear legs pushing less, [`sideflip_r9`](presets/sideflip_r9.json)) was found on the robot from its recordings. The sim's battery voltage is a correction knob too: the real robot at 12.3 V spins like the sim at about 13-14.5 V, which is why the sim results above are at 13.8 V.

The whole story of both flips, the side flip's search and real-robot tuning, and what does not work on this robot (a front flip, a spin jump) is in **[docs/08: How to make a flip](docs/08-making-flips.md)**.

## Quick start

**New here?** [GUIDE.md](GUIDE.md) walks through using it, tuning a flip, and building your own moves.

```bash
git clone https://github.com/Bariest/minipupper-backflip && cd minipupper-backflip
pip install -r requirements.txt

python scripts/simulate.py backflip2 --volts 13.8 --robust                 # the backflip on 10 robot models
python scripts/simulate.py sideflip sideflip_right --volts 13.8 --robust   # both side flips (reports the roll)
python scripts/simulate.py backflip2 --volts 13.8 --video backflip.mp4     # slow-motion video (needs ffmpeg)
python scripts/optimize.py k7_405                                          # CMA-ES, ~10 min on 2 cores
python scripts/analyze_recording.py --all                                  # measure the recorded flips
python scripts/export_c.py                                                 # tables -> firmware/presets/*.h
python -m pytest                                                           # tests, incl. C player == Python player
```

Rendering needs an OpenGL context. On a headless Linux machine, set `MUJOCO_GL=egl`.

## The details

| doc | what's in it |
|---|---|
| [01 How a backflip works](docs/01-how-a-backflip-works.md) | the physics: all the spin comes from a ~200 ms push; rotation = spin rate × time in the air |
| [02 The keyframe flip](docs/02-keyframe-flip.md) | the table format and the 75-line firmware player |
| [03 Simulation](docs/03-simulation.md) | the MuJoCo model and the servo model fitted to real flips |
| [04 Trajectory optimization](docs/04-trajectory-optimization.md) | CMA-ES over many robot models |
| [05 The real robot](docs/05-real-robot.md) | lessons from 36 recorded flips: shoes, floors, twist, calibration, battery |
| [06 Your robot](docs/06-port-to-your-robot.md) | the same method for another quadruped |
| [07 Sim to real: the landing](docs/07-sim-to-real-landing.md) | how a real-robot problem was reproduced and fixed in the sim |
| [08 How to make a flip](docs/08-making-flips.md) | the backflip and the side flip, start to finish |

<details>
<summary><b>Earlier backflips: the K7 family</b> (made with the same method before Backflip 2)</summary>

Each table was made in the simulator, tried on the robot, recorded, and the recordings went back into the simulator.

| table | robot | what changed | on the real robot |
|---|---|---|---|
| K7 | 360 g, no battery, ~14.5 V | soft catch: the front paws reach for the floor and the legs give | landed; the base of every later table (`k7_360`) |
| K7 405 g | 405 g with battery, 12 V | re-timed for the battery's extra weight; front-knee fold capped to fit the servo range | 262-292° at touchdown, 5 / 5 upright, but sat back 40-47° on strong flips |
| O1 | | re-timed in the sim so the front paws touch first | 10 / 11 upright, vaults more |
| S1-S7 | rubber shoes | smaller rear swing (grippy shoes stalled the spin), push timing, twist fixes | S3 best: 6 / 6 upright on carpet |
| G1 | artificial grass | re-timed for a soft floor | not tried |
| K7 405 L2 | 405 g, with / without display | K7 405 g's push, landing re-tuned by CMA-ES on 30 robot models | lands level, with and without the display |
| K7 405 L3 | 405 g, with display | the screen made solid in the sim; front legs reach past the screen and hold | sim: paws first 30 / 30, screen 25 mm clear. Not tried yet ([docs/07](docs/07-sim-to-real-landing.md#the-screen-l3-2026-11-16)) |

<p align="center"><img src="docs/figures/hero_l2.gif" width="820" alt="K7 405 L2 on the real robot next to the simulation, 3x slower"></p>
</details>

## Repository

```
backflip/            Python package
  robot.py             MuJoCo model, servo map, ServoModel (fitted values + ensemble), floors, display on/off
  keyframes.py         Preset: load/save, the player, rail check, knee cap, C export
  sim.py               simulate() -> FlipResult (time series + touchdown, landing, upright...), scores
  recording.py         load real telemetry, measure it the same way
  sysid.py             fit the servo model to recordings
  optimize.py          CMA-ES over a keyframe table, robust over many robot models
  render.py            video / GIF / chronophotograph / sim-next-to-real
  plots.py             the figures
scripts/             command-line tools (simulate, optimize, fit, analyze, export, figures)
presets/             keyframe tables (JSON)                    -> presets/README.md
firmware/            C player + generated preset headers + a host build for testing
model/               MuJoCo model (MJCF + meshes)
data/recordings/     36 real flips, 200 Hz telemetry           -> data/recordings/README.md
media/               videos of real flips, sim-next-to-real      -> media/README.md
docs/                the guide, with figures
tests/               pytest: C/Python player equality, sim, fit, landing and table-building checks
examples/            quickstart.py, premove.py
GUIDE.md             start here: use, tune, make your own moves
```

## Safety

A backflip is hard on the robot. Flip over a firm floor with 1 m of clear space, keep the battery charged, and put a cushion behind the robot the first time you try a new table. Never flip near a table edge. See [docs/05](docs/05-real-robot.md#before-you-flip).

## Contributing

Flips from other Mini Puppers are the most useful contribution. A recording and a video of a flip on a different battery, floor or calibration tells the simulator something new. So do a fix, a new table or a port to another robot. See [CONTRIBUTING.md](CONTRIBUTING.md).

## Citing

If this work helps your research, please cite it. GitHub's "Cite this repository" button uses [CITATION.cff](CITATION.cff).

## Acknowledgements

Developed at [MangDang](https://www.mangdang.net), makers of Mini Pupper. Physics by [MuJoCo](https://mujoco.org). CMA-ES via [`cmaes`](https://github.com/CyberAgentAILab/cmaes).

## License

[MIT](LICENSE), © 2026 MangDang and contributors. This covers the code, the keyframe tables, the recordings, the videos, the figures and the Mini Pupper 4 model and meshes in `model/`, which MangDang releases here under the same license.
