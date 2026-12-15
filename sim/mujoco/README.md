# DigiRunner in MuJoCo (#21)

A MuJoCo model of the robot and a simulator version of `walk.py`, for trying gait settings
before running them on the real robot.

## Setup (once)

```
python3 -m venv ~/.venvs/mujoco
~/.venvs/mujoco/bin/pip install mujoco numpy
cd sim/mujoco
~/.venvs/mujoco/bin/python build_model.py      # writes digirunner.xml and digirunner_battery.xml
```

## Run

```
~/.venvs/mujoco/bin/python sim_walk.py --stand --seconds 10        # standing pose only
~/.venvs/mujoco/bin/python sim_walk.py --balance --step-time 2 --swing 6 --sway 2
~/.venvs/mujoco/bin/mjpython sim_walk.py --balance --view          # watch it (Mac: use mjpython)
```

`sim_walk.py` takes the same options as `walk.py` (`--step-time`, `--swing`, `--sway`, `--backward`,
`--balance --gain --damping`, `--lean-hip-pitch`, `--lean-knee`, `--stand`) plus `--battery`
(battery on the back; default is off the robot) and `--view`. It prints whether it fell, how far
it moved, and the pitch/roll ranges, in the same units and signs as the robot's IMU log.

## Files

| File | What it is |
|---|---|
| `digirunner.urdf` | Source model, from the robot-simulation assignment (geometry from the STEP files, 1.2 kg measured) |
| `meshes/` | STL meshes used by the URDF |
| `build_model.py` | Converts the URDF and adds the floating base, floor, HTD-35H servos, IMU and battery; holds the calibration numbers |
| `digirunner.xml`, `digirunner_battery.xml` | Generated models (battery off / on the back). Don't edit: edit `build_model.py` and rebuild |
| `sim_walk.py` | The `walk.py` gait, standing pose, crouch balance and fall stop, in simulation |
| `calibrate.py` | Fits the model to the real robot's tests (`robot_logs/`); `--check` scores the current model |
| `gait_search.py` | Searches walk.py gait settings that walk forward on many model variants (robust to the model's errors) |
| `robot_logs/` | The robot's IMU logs from 2026-12-14 (`walk.py` output) |

## Conventions

Angles are degrees from each joint's zero with the robot's signs (checked on the robot):
+hip_pitch and +knee move the foot forward, +hip_yaw moves the leg to the robot's left. The model's
"hip_roll" joint is the robot's hip_yaw servo (it physically rolls the leg sideways); the model's
knee axis points the other way, and `sim_walk.py` flips its sign.

## Calibration (2026-12-14)

**Masses** come from the SolidWorks CAD (Max's URDF on `feature/12-urdf-rviz`), moved into this
model's frames: hip bracket 57 g, thigh 70 g, calf with foot and knee servo 148 g (each leg),
body centre of mass 3.4 cm behind the hip pitch axis. The robot weighed 1.2 kg with the batteries,
so the body takes the rest (498 g without, 648 g with the big battery). The big battery is an
Ovonic 3S; 2200 mAh packs are listed at 138-168 g, so the model uses 150 g. Weigh it to be sure.

**Fitted corrections** (`calibrate.py`, which replays the robot's tests from the IMU logs in
`robot_logs/` with `walk.py`'s settings at the time), now in `build_model.CAL`:

| Value | Fitted | Meaning |
|---|---|---|
| `com_x`, `com_z` | -2 cm, -3 cm | body centre of mass further back and lower than the CAD (wiring, screen, Pi and leads aren't fully in the CAD): 5.4 cm behind the hip pitch axis in total |
| `sole_radius` | flat | domed soles (radius 4-14 cm) could not stand at all |
| `kp` | 2 N*m/rad | soft servos: the real HTD-35Hs give under load |
| `friction` | 0.35 | smooth floor: the real robot's feet slide (it shuffles in place) |

How well it matches (`calibrate.py --check`): 7 of 10 tests.

| Test | Robot | Model |
|---|---|---|
| stand, legs straight / crouch 16 (battery on) | falls backward | falls backward |
| stand, crouch 20 (battery on) | slowly tips backward | stands (miss) |
| stand, crouch 24 and 28 (battery on), 24 (off) | stands | stands |
| balance test, crouch 26, 30 s | stands | stands |
| walk forward, battery off, balance 0.5/0.10, 2 s steps, swing 6 | stays up, rocks forward | stays up, rocks less |
| walk forward, battery on, balance 0.8/0.03, 3 s steps, swing 8 | stays up, rocks forward to +26 deg | falls at 8.5 s (miss) |
| walk backward, battery on | falls backward at 16 s | stays up (miss) |

So: trust it for what makes the robot fall backward or forward and for comparing settings; don't
trust exact times or angles. The real robot sits right at the edge of balance, where small
differences decide the outcome. To match it better: weigh the batteries and the body, find the
body's centre of mass (balance it on an edge), and measure how much a servo gives under a known
load. Put the numbers in `build_model.py` and rerun `calibrate.py`. Add new robot logs to
`robot_logs/` and new tests to `TESTS` in `calibrate.py`.

## Gait search (2026-12-14)

`gait_search.py` scores each gait by the distance it walks forward in 20 s, averaged over 9 model
variants (body centre of mass +-1 cm, softer/stiffer servos, slipperier/grippier floor), with a
large penalty for any fall. Findings:

- With `walk.py`'s gait as it was, no setting walks forward: 146 of 400 random gaits stayed up,
  none moved more than 0.3 cm (the robot shuffles in place, as on the real floor). The feet
  never leave the floor, so the swing and stance feet just slide against each other.
- Two additions make it step: `shorten` (crouch the swinging leg deeper, which lifts its foot)
  and `sway_phase` (shift the side sway earlier, so the weight is on the other foot first).
  Both are now in `walk.py` (`--shorten`, `--sway-phase`, plus `--lift`), with the same
  formulas (checked: walk.py and sim_walk.py agree to 0.005 deg).
- Best gait: +4.6 cm in 20 s on average, no falls in 9/9 variants (worst variant +3.1 cm).
  The top 6 agree closely (crouch 21-23, step 2.3-2.5 s, swing 3-4, sway 4-4.5 at +62..+88 deg,
  shorten 7-10, light balance gain ~0.13):

```
python walk.py --step-time 2.45 --swing 3.1 --sway 4.3 --sway-phase 88 --shorten 8 --lift 3 \
  --double-support 0.17 --lean-hip-pitch -21 --lean-knee 21 --balance --gain 0.13 --damping 0.04
```

### Update (evening, 2026-12-14): the feet don't lift

- `sim_walk.py` now measures foot lift (`lift_cm`: how far the whole sole clears the floor each
  step). The gait above lifts the feet 0.00 cm: its forward motion is the feet sliding. On the
  robot it stayed up for 30 s with balance gain 0.5, but the feet didn't lift and it didn't move
  forward, which matches.
- `gait_search.py` now requires lift; with it, no gait in this family lifts a foot cleanly, even
  with stiff servos. Rocking the hip yaws tips each foot onto its rim (the feet are fixed to the
  legs: no ankle), so one edge of each foot stays on the floor.
- Calibration refit with the evening's tests (14 tests): body centre of mass 4 cm further back
  than the CAD, kp 3. All 9 standing/balance tests match; none of the 5 walks do. The robot's
  data also disagrees with itself (the 22:38 walk stood at crouch 24 with the battery off; an
  hour later crouch 24 tipped back), so something on the robot changed in between.
- Open question: a rocking gait that lifts each foot on its outer rim (like rocking toy walkers),
  or an ankle joint.

### Rocking gaits and an ankle (2026-12-15)

- Fixed: the joints kept the URDF's 1.5 N*m `actuatorfrcrange`, capping the HTD-35H servos;
  now 3.4 N*m (calibration score unchanged: the tests never needed more).
- `sim_walk.py` also reports `centre_lift_cm` (the middle of the sole: a foot tipped up on its
  edge counts) and takes `--ankle` (design test: a sideways ankle servo per foot, commanded to
  keep each sole parallel to the body). `gait_search.py --rocking` / `--ankle` use them.
- Result: with the robot as built, rocking (sway up to 15 deg) and with the ankle, the search
  found no gait that lifts a foot (0.0 cm); the best only slide forward 5-8 cm. In a static
  test (weight shifted and held, then one leg crouched deeper) a foot does lift ~2 cm, so the
  smooth sine gait may simply never hold the weight on one foot long enough. Next: a
  step-by-step (static) gait, and the same one-leg test on the real robot.
