"""Search for a walk.py gait that walks forward in MuJoCo on many slightly different robots.

    ~/.venvs/mujoco/bin/python gait_search.py              # broad search + refinement (~20-30 min, all cores)
    ~/.venvs/mujoco/bin/python gait_search.py --quick      # smaller search to try it out

The model isn't an exact copy of the robot (calibrate.py: 7 of 10 tests match), so every gait is
run on a set of variants around the calibrated model: body centre of mass +-1 cm forward/back and
up/down, softer and stiffer servos, slipperier and grippier floor. A gait scores the forward
distance it walks in 20 s, averaged over the variants, minus a large penalty for each variant in
which it falls. Battery off the robot, joints clamped to walk.py's limits.
Prints the best gaits as walk.py command lines.
"""
import argparse
import multiprocessing as mp

import numpy as np

import build_model
import sim_walk

# search space: (low, high) for each walk.py setting
SPACE = {
    "crouch": (24.0, 32.0),         # standing pose: hip_pitch -crouch, knee +crouch (robot: stands from 26, battery off)
    "swing": (2.0, 10.0),           # hip pitch swing; the knee swings the opposite way
    "lift": (0.0, 8.0),             # extra hip pitch while the foot swings forward
    "sway": (0.0, 15.0),            # side-to-side weight shift / rocking on the hip yaws
    "step_time": (0.8, 3.0),        # seconds per step cycle
    "double_support": (0.0, 0.6),
    "gain": (0.3, 0.8),             # crouch balance (robot: 0.13 fell, 0.5 stayed up)
    "damping": (0.03, 0.12),
    "shorten": (0.0, 25.0),         # extra crouch of the swinging leg (lifts its foot)
    "sway_phase": (-90.0, 90.0),    # shift of the sway timing (deg)
}
MIN_LIFT_CM = 1.5                   # both feet must clear the floor by this much each step
OPTIONS = {"ankle": False, "metric": "lift_cm"}   # set from the command line
SECONDS = 20.0
FALL_PENALTY = 30.0                 # cm lost per variant that falls


def variants(n):
    """Robots around the calibrated model: (com_dx, com_dz, kp, friction). The first is the
    calibrated model itself; the rest spread around it."""
    c = build_model.CAL
    base = [(0.0, 0.0, c["kp"], c["friction"])]
    grid = [(dx, dz, kp, fr) for dx in (-0.01, 0.01) for dz in (-0.01, 0.01)
            for kp, fr in ((c["kp"] * 0.75, c["friction"] * 0.6), (c["kp"] * 1.5, c["friction"] * 1.8))]
    rng = np.random.default_rng(7)
    rng.shuffle(grid)
    return base + grid[: n - 1]


_model = None


def run(gait, variant):
    global _model
    if _model is None:
        _model = build_model.load(False, {"ankle": OPTIONS["ankle"]})
    m = _model
    base = m.body("base_link").id
    ipos0 = m.body_ipos[base].copy()
    fr0 = m.geom_friction[:, 0].copy()
    dx, dz, kp, fr = variant
    m.body_ipos[base] = ipos0 + np.array([dx, 0.0, dz])
    m.actuator_gainprm[:, 0] = kp
    m.actuator_biasprm[:, 1] = -kp
    m.geom_friction[:, 0] = fr
    try:
        r = sim_walk.simulate(m, seconds=SECONDS, lean={"hip_yaw": 0.0, "hip_pitch": -gait["crouch"], "knee": gait["crouch"]},
                              swing=gait["swing"], lift=gait["lift"], sway=gait["sway"], step_time=gait["step_time"],
                              double_support=gait["double_support"], balance=gait["gain"] > 0.02,
                              gain=gait["gain"], damping=gait["damping"],
                              shorten=gait["shorten"], sway_phase=gait["sway_phase"])
    finally:
        m.body_ipos[base] = ipos0
        m.geom_friction[:, 0] = fr0
    return (r["fell"] is not None, float(r["moved_cm"][0]), float(r["moved_cm"][1]),
            (r["fell"][0] if r["fell"] else SECONDS), r[OPTIONS["metric"]])


def evaluate(args):
    gait, vs, opts = args if len(args) == 3 else (*args, None)
    if opts:
        OPTIONS.update(opts)
    results = [run(gait, v) for v in vs]
    falls = sum(r[0] for r in results)
    fwd = np.array([r[1] for r in results])
    side = np.array([abs(r[2]) for r in results])
    lift = np.array([r[4] for r in results])
    # forward distance only counts if the feet really step: short of MIN_LIFT_CM costs 15 cm per cm
    score = (fwd.mean() - FALL_PENALTY * falls - 0.3 * side.mean() - 0.5 * fwd.std()
             - 15 * max(0.0, MIN_LIFT_CM - lift.mean()))
    return score, gait, {"falls": falls, "of": len(vs), "fwd_mean": fwd.mean(), "fwd_min": fwd.min(),
                         "side": side.mean(), "lift": lift.mean(), "lift_min": lift.min(),
                         "first_fall": min(r[3] for r in results)}


def random_gaits(n, rng):
    return [{k: float(rng.uniform(lo, hi)) for k, (lo, hi) in SPACE.items()} for _ in range(n)]


def perturb(g, rng, scale):
    out = {}
    for k, (lo, hi) in SPACE.items():
        out[k] = float(np.clip(g[k] + rng.normal(0, scale * (hi - lo)), lo, hi))
    return out


def command(g):
    bal = f" --balance --gain {g['gain']:.2f} --damping {g['damping']:.2f}" if g["gain"] > 0.02 else ""
    return (f"python walk.py --step-time {g['step_time']:.2f} --swing {g['swing']:.1f} --sway {g['sway']:.1f} "
            f"--sway-phase {g['sway_phase']:.0f} --shorten {g['shorten']:.1f} --lift {g['lift']:.1f} "
            f"--double-support {g['double_support']:.2f} --lean-hip-pitch {-g['crouch']:.0f} --lean-knee {g['crouch']:.0f}{bal}")


def show(results, k):
    for score, g, st in results[:k]:
        print(f"  score {score:+6.1f} | forward {st['fwd_mean']:+5.1f} cm (worst {st['fwd_min']:+5.1f}), "
              f"falls {st['falls']}/{st['of']}, side drift {st['side']:.1f} cm, feet lift {st['lift']:.1f} cm (min {st['lift_min']:.1f})")
        print(f"     {command(g)}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--ankle", action="store_true", help="design test: model with a sideways ankle servo per foot")
    ap.add_argument("--rocking", action="store_true",
                    help="count a step when the MIDDLE of the sole lifts (a foot tipped on its edge counts)")
    a = ap.parse_args()
    OPTIONS.update(ankle=a.ankle, metric="centre_lift_cm" if a.rocking else "lift_cm")
    print(f"model: {'with a sideways ankle servo per foot' if a.ankle else 'the robot as built'}; "
          f"lift measured at {'the middle of the sole' if a.rocking else 'the whole sole'}", flush=True)
    rng = np.random.default_rng(a.seed)
    n1, v1, keep, n2, v2 = (120, 3, 10, 6, 6) if a.quick else (900, 3, 30, 20, 9)
    with mp.Pool() as pool:
        vs = variants(v1)
        print(f"stage 1: {n1} random gaits x {len(vs)} robot variants ...", flush=True)
        res = sorted(pool.map(evaluate, [(g, vs, dict(OPTIONS)) for g in random_gaits(n1, rng)]), key=lambda x: -x[0])
        show(res, 5)
        vs = variants(v2)
        print(f"\nstage 2: refining the best {keep} ({n2} variations each) on {len(vs)} robot variants ...", flush=True)
        cands = [g for _, g, _ in res[:keep]]
        cands += [perturb(g, rng, s) for g in cands for s in [0.08] * (n2 // 2) + [0.03] * (n2 - n2 // 2)]
        res = sorted(pool.map(evaluate, [(g, vs, dict(OPTIONS)) for g in cands]), key=lambda x: -x[0])
    print("\nbest gaits (robust over all robot variants):")
    show(res, 6)


if __name__ == "__main__":
    main()
