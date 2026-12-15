# Presets

Keyframe tables (`*.json`, loaded by `backflip.Preset.load`). Frames are servo ticks relative to the stand pose (frame 0 is the stand). Servos 1..12 = FR hip/thigh/knee, FL, RR, RL. 1 tick = 0.3027°, times are in ms. The front-knee cap (470 ticks) and the firmware's +6 ms landing shift on frame 5 are already included.

| file | table | on the real robot |
|---|---|---|
| `backflip2.json` | **Backflip 2** | **the Backflip button.** A Mini Pupper maker's hand-made table (paw positions → servo ticks). Lands paws first on Strong gains at 12 V. Sim: upright 9 / 10 at 13.8 V (the sim needs ~13-14.5 V to match the real 12.3 V robot) ([docs/08](../docs/08-making-flips.md#backflip-2)) |
| `sideflip.json` | **Side flip** | **the Side flip (left) button.** Rolls over its left side. Searched in the sim with CMA-ES; real: 8 of 11 landed in one session (3 over-rolled to ~520°), lands after the servo recalibration. Sim: upright 10 / 10 at 12.3-14.5 V ([docs/08](../docs/08-making-flips.md#side-flip)) |
| `sideflip_right.json` | **Side flip right** | **the Side flip (right) button.** `sideflip` mirrored left ↔ right. Sim: upright 10 / 10 at 12.3 and 13.8 V |
| `sideflip_r9.json` | Side flip R9 | the rear legs' pushes ~9 mm shorter, tuned **on the robot**: nose-down at touchdown 35° instead of 44-46°, 3 / 3 landed. The sim disagrees (7 / 10) - see [docs/08](../docs/08-making-flips.md#3-the-robot-and-where-the-sim-was-wrong) |
| `k7_405_l2.json` | **Backflip K7 405 L2** | the best of the K7 family. K7 405 g's push with a re-tuned landing. On the robot: 2 / 2 filmed flips (with and without the display) landed level, no sit-back. Sim: upright 30 / 30 over 11.5-13.5 V ([docs/07](../docs/07-sim-to-real-landing.md)) |
| `k7_405_l3.json` | **Backflip K7 405 L3** | **screen-safe** (with the display fitted): the front paws touch before the screen. With the screen as a solid box in the sim, K7 405 g and L2 hit it first on every flip; L3 lands paws first 30 / 30 with the screen ~25 mm clear, upright 24 / 24 at 12-13.5 V. Carpet or mat, not a slippery table. **Not yet tried on the robot** |
| `k7_405.json` | Backflip K7 405 g | previous version: 262-292° at touchdown, 5 / 5 upright, but sat back 40-47° after strong flips. Safer on a tired battery (< ~11.5 V) |
| `k7_405_opt.json` | K7 405 g after CMA-ES | sim: paws first on 10 / 10 robot models (K7 405 g: 2 / 10). **Not yet tried on the robot** |
| `o1.json` | O1 | 253°, 10 / 11 upright: paws first more often, vaults more |
| `s3.json` | S3 | for rubber shoes on carpet: 237°, 6 / 6 upright. Weaker without shoes |
| `g1.json` | G1 | re-timed for artificial grass in the sim. Not tried on the robot |
| `k7_360.json` | K7 | the original flip for the 360 g robot (no battery) at ~14.5 V, kept for comparison |

```
python scripts/simulate.py k7_405_l2 k7_405 --robust      # compare on the 10 robot models
python scripts/simulate.py sideflip sideflip_right --volts 13.8 --robust   # side flips: reports the roll
python scripts/export_c.py                                # -> firmware/presets/*.h
```
