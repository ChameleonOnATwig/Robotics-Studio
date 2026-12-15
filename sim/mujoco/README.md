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
| `build_model.py` | Converts the URDF and adds the floating base, floor, LX-16A servos, IMU and battery; holds the calibration numbers |
| `digirunner.xml`, `digirunner_battery.xml` | Generated models (battery off / on the back). Don't edit: edit `build_model.py` and rebuild |
| `sim_walk.py` | The `walk.py` gait, standing pose, crouch balance and fall stop, in simulation |
| `calibrate.py` | Fits the model to the real robot's tests (`robot_logs/`); `--check` scores the current model |
| `robot_logs/` | The robot's IMU logs from 2026-12-14 (`walk.py` output) |

## Conventions

Angles are degrees from each joint's zero with the robot's signs (checked on the robot):
+hip_pitch and +knee move the foot forward, +hip_yaw moves the leg to the robot's left. The model's
"hip_roll" joint is the robot's hip_yaw servo (it physically rolls the leg sideways); the model's
knee axis points the other way, and `sim_walk.py` flips its sign.

## Calibration (2026-12-14)

`calibrate.py` replays the real robot's tests in simulation (the standing tests at each crouch,
a 30 s balance test and three walks, using `walk.py`'s settings at the time and the IMU logs in
`robot_logs/`) and searched 2,500 combinations of centre of mass, sole shape, servo stiffness and
floor friction. Best fit, now in `build_model.CAL`:

| Value | Fitted | Meaning |
|---|---|---|
| `com_x` | -5.75 cm | body centre of mass further back than the STEP estimate |
| `com_z` | -2 cm | ... and lower |
| `sole_radius` | flat | domed soles (radius 4-14 cm) could not stand at all |
| `kp` | 2 N*m/rad | soft servos: the real LX-16As give under load |
| `friction` | 0.35 | smooth floor: the real robot's feet slide (it shuffles in place) |

How well it matches (`calibrate.py --check`): 7 of 10 tests match; the backward walk falls the
right way but 5 s too early.

| Test | Robot | Model |
|---|---|---|
| stand, legs straight / crouch 16 (battery on) | falls backward | falls backward |
| stand, crouch 20 (battery on) | slowly tips backward | stands (miss) |
| stand, crouch 24 and 28 (battery on), 24 (off) | stands | stands |
| balance test, crouch 26, 30 s | stands | stands |
| walk forward, battery off, balance 0.5/0.10, 2 s steps, swing 6 | stays up, rocks forward | stays up, rocks less |
| walk backward, battery on | falls backward at 16 s | falls backward at 10.6 s |
| walk forward, battery on, balance 0.8/0.03, 3 s steps, swing 8 | stays up, rocks forward to +26 deg | rocks forward, falls at 6.7 s (miss) |

So: trust it for what makes the robot fall backward or forward and for comparing settings; don't
trust exact times or angles. The real robot sits right at the edge of balance, where small
differences decide the outcome. To match it better, measure instead of fitting: weigh the body,
legs and battery, find the body's centre of mass (balance it on an edge), and measure how much
a servo gives under a known load. Then put the numbers in `build_model.py` and rerun
`calibrate.py`. Add new robot logs to `robot_logs/` and new tests to `TESTS` in `calibrate.py`.
