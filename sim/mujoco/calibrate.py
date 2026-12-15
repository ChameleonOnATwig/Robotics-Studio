"""Fit the MuJoCo model to the real robot: replays the robot's tests (2026-12-14) in simulation
for every combination of calibration values, scores how well each matches, prints the best.

    ~/.venvs/mujoco/bin/python calibrate.py            # full search (a few minutes, all CPU cores)
    ~/.venvs/mujoco/bin/python calibrate.py --check    # score only the values in build_model.CAL

Fitted values: base centre of mass (forward/back and up/down), sole curvature, servo stiffness,
foot-floor friction.
Real results come from robot_logs/ (walk.py's IMU logs) and from standing tests noted by hand.
Pitch is compared RELATIVE to the starting pose (the robot's IMU zero and the model's differ).
"""
import argparse
import csv
import itertools
import multiprocessing as mp
import pathlib

import numpy as np

import build_model
import sim_walk

HERE = pathlib.Path(__file__).resolve().parent

# (name, battery on the back, settings as walk.py ran them, expected result)
# expected: "stand" | "back" (falls backward) | "forward_fall" | "forward_ok" (stands or tips forward, never back)
# log: robot_logs file whose relative pitch the run should match; fall_t: when the real robot fell
CROUCH = lambda c: {"hip_yaw": 0.0, "hip_pitch": -c, "knee": c}
STAND = dict(stand=True, seconds=8)
TESTS = [
    ("stand 0, battery on", True, {**STAND, "lean": CROUCH(0)}, "back", None, None),
    ("stand 16, battery on", True, {**STAND, "lean": CROUCH(16)}, "back", None, None),
    ("stand 20, battery on", True, {**STAND, "lean": CROUCH(20)}, "back", None, None),
    ("stand 24, battery on", True, {**STAND, "lean": CROUCH(24)}, "stand", None, None),
    ("stand 28, battery on", True, {**STAND, "lean": CROUCH(28)}, "forward_ok", None, None),
    # battery off, 23:30 (the 22:38 walk had stood at 24; later tests tipped back at 21 and 24)
    ("stand 21, battery off", False, {**STAND, "lean": CROUCH(21)}, "back", None, None),
    ("stand 24, battery off", False, {**STAND, "lean": CROUCH(24)}, "back", None, None),
    ("stand 26, battery off", False, {**STAND, "lean": CROUCH(26)}, "stand", None, None),
    ("balance test 26, battery on", True,
     dict(stand=True, balance=True, gain=0.8, damping=0.03, seconds=30, lean=CROUCH(26)),
     "stand", "walk_2026-12-14_21-47-19.csv", None),
    ("walk fwd 28, battery on", True,
     dict(balance=True, gain=0.8, damping=0.03, step_time=3, swing=8, sway=0, seconds=20, lean=CROUCH(28)),
     "stand", "walk_2026-12-14_21-50-58.csv", None),
    ("walk back 28, battery on", True,
     dict(backward=True, balance=True, gain=0.8, damping=0.03, step_time=3, swing=6, sway=0, seconds=20, lean=CROUCH(28)),
     "back", "walk_2026-12-14_21-56-02.csv", 16.0),
    ("walk fwd 24, battery off", False,
     dict(balance=True, gain=0.5, damping=0.10, step_time=2, swing=6, sway=0, seconds=20, lean=CROUCH(24)),
     "stand", "walk_2026-12-14_22-38-11.csv", None),
    # the gait from gait_search.py, run on the robot (feet did not lift, no forward motion)
    ("search gait, balance 0.13, battery off", False,
     dict(balance=True, gain=0.13, damping=0.04, step_time=2.45, swing=3.1, lift=3.0, sway=4.3, sway_phase=88,
          shorten=8, double_support=0.17, seconds=30, lean=CROUCH(26)),
     "forward_fall", "walk_2026-12-14_23-33-43.csv", 17.8),
    ("search gait, balance 0.5, battery off", False,
     dict(balance=True, gain=0.5, damping=0.10, step_time=2.45, swing=3.1, lift=3.0, sway=4.3, sway_phase=88,
          shorten=8, double_support=0.17, seconds=30, lean=CROUCH(26)),
     "stand", "walk_2026-12-14_23-35-13.csv", None),
]

GRID = {
    # Masses and centres of mass come from the CAD (build_model.CAD_*); only corrections are fitted.
    # (Earlier passes without the CAD: domed soles could not stand, so the sole is flat.)
    "sole_radius": [None],
    "com_x": [-0.045, -0.04, -0.035, -0.03, -0.025, -0.02, -0.01, 0.0],
    "com_z": [-0.03, -0.02, 0.0, 0.02],
    "kp": [2.0, 3.0, 5.0, 8.0],
    "friction": [0.2, 0.35, 0.5, 0.9],         # foot-floor sliding friction
}


def real_stats(name):
    rows = list(csv.DictReader(open(HERE / "robot_logs" / name)))
    t = np.array([float(r["time_s"]) for r in rows])
    p = np.array([float(r["pitch_deg"]) for r in rows])
    rel = p - p[t < 1.0].mean()
    return np.percentile(rel, 5), np.percentile(rel, 95), rel.mean()


def sim_stats(r):
    rel = r["pitch"] - (r["target"] if r["target"] is not None else 0.0)
    return np.percentile(rel, 5), np.percentile(rel, 95), rel.mean()


_models = {}


def model_for(sole, battery):
    key = (sole, battery)
    if key not in _models:
        _models[key] = build_model.load(battery, {"sole_radius": sole, "com_x": 0.0, "com_z": 0.0})
    return _models[key]


def score(cal, verbose=False):
    total, notes = 0.0, []
    for name, battery, settings, expect, log, fall_t in TESTS:
        m = model_for(cal["sole_radius"], battery)
        base = m.body("base_link").id
        ipos0 = m.body_ipos[base].copy()
        m.body_ipos[base] = ipos0 + np.array([cal["com_x"], 0.0, cal["com_z"]])
        m.actuator_gainprm[:, 0] = cal["kp"]
        m.actuator_biasprm[:, 1] = -cal["kp"]
        m.geom_friction[:, 0] = cal.get("friction", 0.9)
        r = sim_walk.simulate(m, **settings)
        m.body_ipos[base] = ipos0
        fell = r["fell"]
        direction = None if not fell else ("back" if fell[1] < 0 else "forward" if abs(fell[1]) >= abs(fell[2]) else "side")
        s = 0.0
        if expect == "stand":
            if fell:
                s += 10 + 5 * (1 - fell[0] / settings["seconds"])
        elif expect == "back":
            if direction != "back":
                s += 10
            elif fall_t is not None:
                s += abs(fell[0] - fall_t) / 4
        elif expect == "forward_ok" and direction == "back":
            s += 10
        elif expect == "forward_fall":
            if direction != "forward":
                s += 10
            elif fall_t is not None:
                s += abs(fell[0] - fall_t) / 4
        if log and r["target"] is not None and len(r["pitch"]) > 20:
            rp5, rp95, rmean = real_stats(log)
            sp5, sp95, smean = sim_stats(r)
            s += (abs(sp5 - rp5) + abs(sp95 - rp95) + abs(smean - rmean)) / 6
        if not settings.get("stand"):            # the real robot shuffled in place (moved < ~3 cm)
            s += max(0.0, abs(r["moved_cm"][0]) - 3) / 4
        total += s
        if verbose:
            res = f"FELL {direction} at {fell[0]:.1f} s" if fell else "stayed up"
            extra = ""
            if log and r["target"] is not None and len(r["pitch"]) > 20:
                rp5, rp95, rmean = real_stats(log)
                sp5, sp95, smean = sim_stats(r)
                extra = (f" | tilt vs start: sim {sp5:+5.1f}..{sp95:+5.1f} (mean {smean:+5.1f}), "
                         f"robot {rp5:+5.1f}..{rp95:+5.1f} (mean {rmean:+5.1f})")
            if not settings.get("stand"):
                extra += f" | moved {r['moved_cm'][0]:+.1f} cm (robot ~0)"
            notes.append(f"  {'OK ' if s < 3 else 'XX '}{name:30s} expect {expect:10s} sim: {res}{extra}  [score {s:.1f}]")
    if verbose:
        print("\n".join(notes))
    return total


def _work(values):
    cal = dict(zip(GRID, values))
    try:
        return score(cal), cal
    except Exception as e:                    # a broken combination must not stop the search
        return 1e9, {**cal, "error": str(e)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--check", action="store_true", help="score only build_model.CAL, with details")
    a = ap.parse_args()
    if a.check:
        cal = build_model.CAL
        print("calibration:", cal)
        print(f"total score {score(cal, verbose=True):.1f} (lower is better; under 3 per test = good match)")
        return
    combos = list(itertools.product(*GRID.values()))
    print(f"{len(combos)} combinations x {len(TESTS)} tests on {mp.cpu_count()} cores ...", flush=True)
    with mp.Pool() as pool:
        results = sorted(pool.map(_work, combos, chunksize=4), key=lambda x: x[0])
    failed = [cal for s, cal in results if "error" in cal]
    if failed:
        print(f"WARNING: {len(failed)} combinations failed, e.g. {failed[0]}")
    print("best 8:")
    for s, cal in results[:8]:
        print(f"  score {s:6.1f}  {cal}")
    print("\nbest in detail:")
    score(results[0][1], verbose=True)


if __name__ == "__main__":
    main()
