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
calibrate.py calls simulate() to replay the real robot's tests.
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
PHASE_OFFSET = {"left": 0.0, "right": math.pi}
STEP_DT = 0.05            # walk.py sends new positions 20 times a second
RAMP_STEPS = 2
FALL_ANGLE = 30.0
SOLE_Z = -0.0968          # m, the sole's lowest point in the calf frame (build_model.SOLE_BOTTOM_Z)
SETTLE = 1.5              # s holding the starting pose before stepping (walk.py's go_neutral + IMU wait)
# walk.py's joint limits (degrees from zero, 2026-12-14): commands are clamped to these, like on the robot
WALK_LIMITS = {"hip_yaw": (-30.0, 30.0), "hip_pitch": (-52.0, 40.0), "knee": (-40.0, 52.0)}

# walk.py's settings on 2026-12-14
DEFAULTS = dict(lean={"hip_yaw": 0.0, "hip_pitch": -24.0, "knee": 24.0}, swing=8.0, lift=3.0, sway=3.0,
                step_time=3.0, double_support=0.3, backward=False, stand=False, balance=False,
                shorten=0.0, sway_phase=0.0,   # not in walk.py yet: see simulate()
                gain=0.5, damping=0.10, max_correction=12.0, seconds=20.0)


def tilt(data):
    """(pitch, roll) in degrees like imu.py: pitch > 0 leaning forward, roll > 0 leaning right."""
    R = data.site("imu").xmat.reshape(3, 3)
    return (math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0])))),
            math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 1])))))


def gait_table(swing, lift, sway):
    """walk.py's per-leg swing/lift/sway: knee swings opposite the hip pitch; sway has opposite
    signs on the two legs because the right leg runs half a cycle behind."""
    return {"left": {"hip_yaw": (0, 0, sway), "hip_pitch": (swing, lift, 0), "knee": (-swing, 0, 0)},
            "right": {"hip_yaw": (0, 0, -sway), "hip_pitch": (swing, lift, 0), "knee": (-swing, 0, 0)}}


def simulate(model, view=False, **kw):
    """Run one test like walk.py does. Returns a dict: fell (None or (t, pitch, roll)), moved_cm,
    target, and pitch/roll/correction samples (one per servo command, 20 per second)."""
    o = {**DEFAULTS, **kw}
    lean = {**DEFAULTS["lean"], **o["lean"]}
    gait = gait_table(o["swing"], o["lift"], o["sway"])
    m = model
    d = mujoco.MjData(m)
    act = {(s, j): m.actuator(f"{s}_{SIM_JOINT[j][0]}").id for s in SIDES for j in SIM_JOINT}
    qadr = {(s, j): m.jnt_qposadr[m.joint(f"{s}_{SIM_JOINT[j][0]}").id] for s in SIDES for j in SIM_JOINT}

    def command(angles):
        for key, deg in angles.items():
            lo_deg, hi_deg = WALK_LIMITS[key[1]]
            deg = min(hi_deg, max(lo_deg, deg))
            lo, hi = m.actuator_ctrlrange[act[key]]
            d.ctrl[act[key]] = min(hi, max(lo, math.radians(deg) * SIM_JOINT[key[1]][1]))

    stand = {(s, j): lean[j] for s in SIDES for j in SIM_JOINT}
    for key, deg in stand.items():               # start in the standing pose, feet just on the floor
        d.qpos[qadr[key]] = math.radians(deg) * SIM_JOINT[key[1]][1]
    command(stand)
    if m.nu > 6:
        for s in SIDES:
            d.ctrl[m.actuator(f"{s}_ankle_roll").id] = 0.0
    for z in np.arange(0.40, 0.05, -0.0005):
        d.qpos[2] = z
        mujoco.mj_forward(m, d)
        if d.ncon:
            d.qpos[2] = z + 0.001
            break
    mujoco.mj_forward(m, d)
    start_xy = d.qpos[0:2].copy()

    viewer = None
    if view:
        from mujoco import viewer as mj_viewer   # on a Mac this needs mjpython
        viewer = mj_viewer.launch_passive(m, d)
    ankle = {side: m.actuator(f"{side}_ankle_roll").id for side in SIDES} if m.nu > 6 else None
    sole_body = {side: m.body(f"{side}_foot" if ankle else f"{side}_calf_link").id for side in SIDES}
    sole_z = SOLE_Z - (m.body(f"left_foot").pos[2] if ankle else 0.0)
    calf = sole_body
    corners = np.array([[x, y, sole_z] for x in (-0.026, 0.026) for y in (-0.026, 0.026)])

    def sole_height(side):
        """Height (m) of the lowest corner of this foot's sole above the floor."""
        return float(np.min(d.xpos[calf[side]][2] + corners @ d.xmat[calf[side]].reshape(3, 3)[2]))

    def sole_centre(side):
        """Height (m) of the middle of the sole: counts a foot tipped up on its edge as lifted."""
        return float(d.xpos[calf[side]][2] + np.array([0.0, 0.0, sole_z]) @ d.xmat[calf[side]].reshape(3, 3)[2])

    target = prev = None
    corr = 0.0
    log, fell, soles = [], None, []
    next_cmd, wall0 = 0.0, time.time()
    while d.time < SETTLE + o["seconds"]:
        if d.time >= next_cmd:                   # a servo command 20 times a second, like walk.py
            next_cmd += STEP_DT
            t = d.time - SETTLE
            pitch, roll = tilt(d)
            if abs(pitch) > FALL_ANGLE or abs(roll) > FALL_ANGLE:
                fell = (max(t, 0.0), pitch, roll)
                break
            if t < 0:
                command(stand)
            else:
                if target is None:
                    target = pitch               # walk.py: target measured in the starting pose
                rate = 0.0 if prev is None else (pitch - prev) / STEP_DT
                prev = pitch
                if o["balance"]:
                    corr = -(o["gain"] * (pitch - target) + o["damping"] * rate)
                    corr = max(-o["max_correction"], min(o["max_correction"], corr))
                amount = 0.0 if o["stand"] else min(1.0, t / (RAMP_STEPS * o["step_time"]))
                phase = (2 * math.pi * t / o["step_time"]) % (2 * math.pi)
                if o["backward"]:
                    phase = (-phase) % (2 * math.pi)
                angles = {}
                for s in SIDES:
                    p = phase + PHASE_OFFSET[s]
                    lift_amount = max(0.0, (math.cos(p) - o["double_support"]) / (1 - o["double_support"]))
                    for j in SIM_JOINT:
                        sw, lf, sy = gait[s][j]
                        # sway_phase (deg) shifts the side sway earlier (+) or later; shorten (deg)
                        # crouches the swinging leg deeper (hip -, knee +, calf stays vertical),
                        # which pulls its foot off the floor (walk.py --sway-phase / --shorten).
                        motion = (sw * math.sin(p) + lf * lift_amount
                                  + sy * math.cos(p + math.radians(o["sway_phase"]))
                                  + {"hip_pitch": -1, "knee": 1}.get(j, 0) * o["shorten"] * lift_amount)
                        angles[(s, j)] = lean[j] + amount * motion + {"hip_pitch": -corr, "knee": corr}.get(j, 0.0)
                command(angles)
                if ankle:                                # keep each sole parallel to the body
                    for s in SIDES:
                        d.ctrl[ankle[s]] = -d.ctrl[act[(s, "hip_yaw")]]
                log.append((t, pitch, roll, corr))
            soles.append((t, sole_height("left"), sole_height("right"), sole_centre("left"), sole_centre("right")))
        mujoco.mj_step(m, d)
        if viewer:
            if not viewer.is_running():
                break
            viewer.sync()
            lag = d.time - (time.time() - wall0)
            if lag > 0:
                time.sleep(lag)
    if viewer:
        viewer.close()
    arr = np.array(log) if log else np.zeros((1, 4))
    return {"fell": fell, "moved_cm": (d.qpos[0:2] - start_xy) * 100, "target": target,
            "t": arr[:, 0], "pitch": arr[:, 1], "roll": arr[:, 2], "corr": arr[:, 3],
            "lift_cm": foot_lift_cm([x[:3] for x in soles], o["step_time"]),
            "centre_lift_cm": foot_lift_cm([(x[0], x[3], x[4]) for x in soles], o["step_time"])}


def foot_lift_cm(soles, step_time):
    """How high the feet lift: for each foot, the highest point its sole reaches in each full step
    cycle (after the ramp), above its resting height; the median over cycles; the smaller foot."""
    if not soles:
        return 0.0
    a = np.array(soles)
    rest = a[a[:, 0] < 0, 1:].mean(axis=0) if (a[:, 0] < 0).any() else a[0, 1:]
    walk = a[a[:, 0] >= RAMP_STEPS * step_time]
    if len(walk) == 0:
        return 0.0
    cyc = np.floor((walk[:, 0] - RAMP_STEPS * step_time) / step_time)
    full = [c for c in np.unique(cyc) if (cyc == c).sum() >= 0.8 * step_time / STEP_DT]
    if not full:
        return 0.0
    peaks = np.array([walk[cyc == c, 1:].max(axis=0) - rest for c in full])
    return float(np.median(peaks, axis=0).min() * 100)


def main():
    ap = argparse.ArgumentParser(description="DigiRunner walk.py gait in MuJoCo.")
    ap.add_argument("--seconds", type=float, default=DEFAULTS["seconds"])
    ap.add_argument("--stand", action="store_true", help="hold the standing pose only")
    ap.add_argument("--battery", action="store_true", help="battery on the back (default: off the robot)")
    ap.add_argument("--ankle", action="store_true", help="design test: add a sideways ankle servo to each foot")
    ap.add_argument("--step-time", type=float, default=DEFAULTS["step_time"])
    ap.add_argument("--swing", type=float, default=DEFAULTS["swing"])
    ap.add_argument("--sway", type=float, default=DEFAULTS["sway"])
    ap.add_argument("--lift", type=float, default=DEFAULTS["lift"], help="extra hip pitch while the foot swings forward")
    ap.add_argument("--double-support", type=float, default=DEFAULTS["double_support"])
    ap.add_argument("--shorten", type=float, default=DEFAULTS["shorten"])
    ap.add_argument("--sway-phase", type=float, default=DEFAULTS["sway_phase"])
    ap.add_argument("--backward", action="store_true")
    for j, v in DEFAULTS["lean"].items():
        ap.add_argument(f"--lean-{j.replace('_', '-')}", type=float, default=v)
    ap.add_argument("--balance", action="store_true")
    ap.add_argument("--gain", type=float, default=DEFAULTS["gain"])
    ap.add_argument("--damping", type=float, default=DEFAULTS["damping"])
    ap.add_argument("--max-correction", type=float, default=DEFAULTS["max_correction"])
    ap.add_argument("--view", action="store_true", help="open the viewer (run with mjpython on a Mac)")
    ap.add_argument("--quiet", action="store_true")
    a = ap.parse_args()

    if a.ankle:
        import build_model
        model = build_model.load(a.battery, {"ankle": True})
    else:
        model = mujoco.MjModel.from_xml_path(str(HERE / ("digirunner_battery.xml" if a.battery else "digirunner.xml")))
    lean = {j: getattr(a, f"lean_{j}") for j in DEFAULTS["lean"]}
    r = simulate(model, view=a.view, lean=lean, swing=a.swing, lift=a.lift, sway=a.sway, step_time=a.step_time,
                 double_support=a.double_support, backward=a.backward, stand=a.stand, balance=a.balance,
                 gain=a.gain, damping=a.damping, max_correction=a.max_correction, seconds=a.seconds,
                 shorten=a.shorten, sway_phase=a.sway_phase)
    mode = "standing" if a.stand else ("walking backward" if a.backward else "walking")
    print(f"{mode} {a.seconds:g} s, battery {'on the back' if a.battery else 'off'}, lean {lean}, step {a.step_time:g} s, "
          f"swing {a.swing:g}, sway {a.sway:g}, balance {'gain %g damping %g' % (a.gain, a.damping) if a.balance else 'off'}")
    print(f"  FELL at {r['fell'][0]:.1f} s (pitch {r['fell'][1]:+.0f}, roll {r['fell'][2]:+.0f})" if r["fell"]
          else f"  stayed up for {a.seconds:g} s")
    print(f"  moved: forward {r['moved_cm'][0]:+.1f} cm, left {r['moved_cm'][1]:+.1f} cm; feet lift {r['lift_cm']:.2f} cm "
          f"(whole sole), {r['centre_lift_cm']:.2f} cm (middle of the sole) per step")
    if r["target"] is not None:
        print(f"  pitch {r['pitch'].min():+.1f}..{r['pitch'].max():+.1f} (target {r['target']:+.1f}), "
              f"roll {r['roll'].min():+.1f}..{r['roll'].max():+.1f}, correction {r['corr'].min():+.1f}..{r['corr'].max():+.1f}")
    if not a.quiet:
        for i in range(0, len(r["t"]), max(1, len(r["t"]) // 10)):
            print(f"    t {r['t'][i]:5.1f}  pitch {r['pitch'][i]:+6.1f}  roll {r['roll'][i]:+6.1f}  correction {r['corr'][i]:+5.1f}")


if __name__ == "__main__":
    main()
