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

## Conventions

Angles are degrees from each joint's zero with the robot's signs (checked on the robot):
+hip_pitch and +knee move the foot forward, +hip_yaw moves the leg to the robot's left. The model's
"hip_roll" joint is the robot's hip_yaw servo (it physically rolls the leg sideways); the model's
knee axis points the other way, and `sim_walk.py` flips its sign.

## Calibration status (2026-12-14)

- Masses: 1.2 kg total; the battery (0.15 kg, an estimate: weigh it) is a separate body on the back.
- Centre of mass: moved 7 cm back from the STEP estimate so that standing matches the real robot
  (legs straight and crouch 16-20 fall backward, crouch 22+ stands; real robot: stands at 24).
- Known gaps: the model stands over a wider range of crouch than the real robot (its foot contact
  is flatter than the real rounded sole), and walking does not match yet (the real robot stayed up
  with balance gain 0.5 / damping 0.10 / step 2 s / swing 6; the model falls backward after 3 s).
  Next: weigh the parts and find the real centre of mass, model the rounded sole, then re-check
  against the robot's IMU logs.
