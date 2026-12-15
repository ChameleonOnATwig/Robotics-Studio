"""Run DigiRunner's walk.py gait in MuJoCo, with the same settings and options as the robot.

    ~/.venvs/mujoco/bin/python sim_walk.py                       # stand, then walk 20 s, print a summary
    ~/.venvs/mujoco/bin/python sim_walk.py --stand --seconds 10  # standing pose only
    ~/.venvs/mujoco/bin/mjpython sim_walk.py --view              # watch it (on a Mac the viewer needs mjpython)
    ... --balance --gain 0.5 --damping 0.10 --step-time 2 --swing 6 --sway 2 --lean-hip-pitch -24 --lean-knee 24
    ... --battery                                                # battery on the back (default: off the robot)

Joint angles are degrees from each joint's zero, with the robot's sign conventions (checked on
the robot 2026-12-14): +hip_pitch and +knee move the foot FORWARD, +hip_yaw moves the leg to the
robot's LEFT. In the model the knee axis points the other way, so its sign is flipped here.
Gait, standing pose, crouch balance and fall stop follow code/walk.py (pose() and
balance_corrections()); the defaults are walk.py's settings on 2026-12-14.
"""
import argparse
import math
import pathlib
import time

import mujoco
import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
SIM_JOINT = {"hip_yaw": ("hip_roll", 1), "hip_pitch": ("hip_pitch", 1), "knee": ("knee", -1)}
SIDES = ("left", "right")

# walk.py settings (2026-12-14), per leg; the right leg runs half a cycle behind
GAIT = {"left": {"hip_yaw": {"swing": 0, "lift": 0, "sway": 3},
                 "hip_pitch": {"swing": 8, "lift": 3, "sway": 0},
                 "knee": {"swing": -8, "lift": 0, "sway": 0}},
        "right": {"hip_yaw": {"swing": 0, "lift": 0, "sway": -3},
                  "hip_pitch": {"swing": 8, "lift": 3, "sway": 0},
                  "knee": {"swing": -8, "lift": 0, "sway": 0}}}
PHASE_OFFSET = {"left": 0.0, "right": math.pi}
LEAN = {"hip_yaw": 0.0, "hip_pitch": -24.0, "knee": 24.0}
STEP_DT = 0.05            # walk.py sends new positions 20 times a second
RAMP_STEPS = 2
FALL_ANGLE = 30.0


def tilt(data):
    """(pitch, roll) in degrees like imu.py: pitch > 0 leaning forward, roll > 0 leaning right."""
    R = data.site("imu").xmat.reshape(3, 3)
    return math.degrees(-math.asin(max(-1, min(1, R[2, 0])))), math.degrees(-math.asin(max(-1, min(1, R[2, 1]))))


def main():
    ap = argparse.ArgumentParser(description="DigiRunner walk.py gait in MuJoCo.")
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--stand", action="store_true", help="hold the standing pose only")
    ap.add_argument("--battery", action="store_true", help="battery on the back (default: off the robot)")
    ap.add_argument("--step-time", type=float, default=3.0)
    ap.add_argument("--swing", type=float, default=None)
    ap.add_argument("--sway", type=float, default=None)
    ap.add_argument("--lift", type=float, default=None, help="extra hip pitch while the foot swings forward")
    ap.add_argument("--double-support", type=float, default=0.3)
    ap.add_argument("--backward", action="store_true")
    for j in LEAN:
        ap.add_argument(f"--lean-{j.replace('_', '-')}", type=float, default=None)
    ap.add_argument("--balance", action="store_true")
    ap.add_argument("--gain", type=float, default=0.5)
    ap.add_argument("--damping", type=float, default=0.10)
    ap.add_argument("--max-correction", type=float, default=12)
    ap.add_argument("--view", action="store_true", help="open the viewer (run with mjpython on a Mac)")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    for j in LEAN:
        v = getattr(a, f"lean_{j}")
        if v is not None:
            LEAN[j] = v
    for side in SIDES:
        for field, val, joints in (("swing", a.swing, ("hip_pitch", "knee")), ("sway", a.sway, ("hip_yaw",)),
                                   ("lift", a.lift, ("hip_pitch",))):
            if val is not None:
                for j in joints:
                    old = GAIT[side][j][field]
                    GAIT[side][j][field] = math.copysign(abs(val), old if old else 1)

    m = mujoco.MjModel.from_xml_path(str(HERE / ("digirunner_battery.xml" if a.battery else "digirunner.xml")))
    d = mujoco.MjData(m)
    act = {(s, j): m.actuator(f"{s}_{SIM_JOINT[j][0]}").id for s in SIDES for j in SIM_JOINT}
    qadr = {(s, j): m.jnt_qposadr[m.joint(f"{s}_{SIM_JOINT[j][0]}").id] for s in SIDES for j in SIM_JOINT}

    def command(angles):
        """angles: {(side, joint): degrees from zero, robot convention} -> servo targets."""
        for key, deg in angles.items():
            lo, hi = m.actuator_ctrlrange[act[key]]
            d.ctrl[act[key]] = min(hi, max(lo, math.radians(deg) * SIM_JOINT[key[1]][1]))

    stand = {(s, j): LEAN[j] for s in SIDES for j in SIM_JOINT}
    # place it standing: joints at the standing pose, lowered until the feet touch the floor
    for key, deg in stand.items():
        d.qpos[qadr[key]] = math.radians(deg) * SIM_JOINT[key[1]][1]
    command(stand)
    for z in np.arange(0.40, 0.05, -0.0005):
        d.qpos[2] = z
        mujoco.mj_forward(m, d)
        if d.ncon:
            d.qpos[2] = z + 0.001
            break
    mujoco.mj_forward(m, d)
    start_xy = d.qpos[0:2].copy()

    viewer = None
    if a.view:
        from mujoco import viewer as mj_viewer          # on a Mac this needs mjpython
        viewer = mj_viewer.launch_passive(m, d)

    settle, balance_target, prev_pitch = 1.5, None, None
    total = settle + (a.seconds if not a.stand else a.seconds)
    corr = 0.0
    log, fell = [], None
    next_cmd, wall0 = 0.0, time.time()
    while d.time < total:
        t = d.time - settle
        pitch, roll = tilt(d)
        if d.time >= next_cmd:                           # a new servo command 20 times a second, like walk.py
            next_cmd += STEP_DT
            if t < 0:
                command(stand)
            else:
                if balance_target is None:
                    balance_target = pitch               # walk.py: target measured in the starting pose
                rate = 0.0 if prev_pitch is None else (pitch - prev_pitch) / STEP_DT
                prev_pitch = pitch
                if a.balance:
                    corr = -(a.gain * (pitch - balance_target) + a.damping * rate)
                    corr = max(-a.max_correction, min(a.max_correction, corr))
                amount = 0.0 if a.stand else min(1.0, t / (RAMP_STEPS * a.step_time))
                phase = (2 * math.pi * t / a.step_time) % (2 * math.pi)
                if a.backward:
                    phase = (-phase) % (2 * math.pi)
                target = {}
                for s in SIDES:
                    p = phase + PHASE_OFFSET[s]
                    lift = max(0.0, (math.cos(p) - a.double_support) / (1 - a.double_support))
                    for j in SIM_JOINT:
                        g = GAIT[s][j]
                        motion = g["swing"] * math.sin(p) + g["lift"] * lift + g["sway"] * math.cos(p)
                        c = {"hip_pitch": -corr, "knee": corr}.get(j, 0.0)
                        target[(s, j)] = LEAN[j] + amount * motion + c
                command(target)
                log.append((t, pitch, roll, corr))
                if abs(pitch) > FALL_ANGLE or abs(roll) > FALL_ANGLE:
                    fell = (t, pitch, roll)
                    break
        mujoco.mj_step(m, d)
        if viewer:
            if not viewer.is_running():
                break
            viewer.sync()
            lag = d.time - (time.time() - wall0)
            if lag > 0:
                time.sleep(lag)

    moved = d.qpos[0:2] - start_xy
    ps, rs, cs = (np.array([x[k] for x in log]) if log else np.zeros(1) for k in (1, 2, 3))
    mode = "standing" if a.stand else ("walking backward" if a.backward else "walking")
    print(f"{mode} {a.seconds:g} s, battery {'on the back' if a.battery else 'off'}, lean {LEAN}, "
          f"step {a.step_time:g} s, swing {abs(GAIT['left']['hip_pitch']['swing']):g}, "
          f"sway {abs(GAIT['left']['hip_yaw']['sway']):g}, balance {'gain %g damping %g' % (a.gain, a.damping) if a.balance else 'off'}")
    if fell:
        print(f"  FELL at {fell[0]:.1f} s (pitch {fell[1]:+.0f}, roll {fell[2]:+.0f})")
    else:
        print(f"  stayed up for {a.seconds:g} s")
    print(f"  moved: forward {moved[0] * 100:+.1f} cm, left {moved[1] * 100:+.1f} cm")
    if balance_target is not None:
        print(f"  pitch {ps.min():+.1f}..{ps.max():+.1f} (target {balance_target:+.1f}), roll {rs.min():+.1f}..{rs.max():+.1f}, "
              f"correction {cs.min():+.1f}..{cs.max():+.1f}")
    if not a.quiet and log:
        for x in log[::max(1, len(log) // 10)]:
            print(f"    t {x[0]:5.1f}  pitch {x[1]:+6.1f}  roll {x[2]:+6.1f}  correction {x[3]:+5.1f}")
    if viewer:
        viewer.close()


if __name__ == "__main__":
    main()
