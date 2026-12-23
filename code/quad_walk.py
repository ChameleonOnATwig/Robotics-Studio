"""
quad_walk.py - trot gait for the four-legged BMO Junior (8 x HTD-35H: hip pitch + knee per leg,
flat hinged feet; parts from robot-transfer/quad8-legs). Runs on the Raspberry Pi next to imu.py.

    python quad_walk.py --zero                 # once, after building: record each joint's zero pose
    python quad_walk.py --check                # lifted: wiggles each joint 10 deg, you confirm directions
    python quad_walk.py --stand                # stand up and hold (Ctrl+C: sit down, go limp)
    python quad_walk.py --seconds 20           # trot forward 20 s (always runs the IMU calibration first)
    python quad_walk.py --seconds 20 --speed 0.8   # 80% of the full stride (slower, safer)
    python quad_walk.py --sim --seconds 20     # same code in the MuJoCo model (on the Mac, needs quad8.py)

Gait = the result of the MuJoCo search (sim/mujoco/quad8.py, 2026-12-15): diagonal legs (front-left +
back-right, then front-right + back-left) step together every 0.5 s, feet move +-4.3 cm, lift 2.2 cm.
The IMU keeps the body level (pushes the feet on the low side down) and holds the heading (the side
that drifts back takes longer steps). In the model (48 runs: 16 robots x 3 servo conditions): no falls,
median 24-26 cm/s, >= 15 cm/s in 46 of 48.

Joint angles: degrees from the zero pose (leg straight down), + moves the foot FORWARD (same as
walk.py). servo angle = zero + direction * joint angle.
"""
import argparse
import csv
import json
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PORT = "/dev/ttyUSB0"
CONFIG_FILE = os.path.join(HERE, "quad_config.json")      # zeros + directions written by --zero / --check

# ---------------------------------------------------------------- the robot
LEGS = ["LF", "RF", "LH", "RH"]
NAMES = {"LF": "front left", "RF": "front right", "LH": "back left", "RH": "back right"}
# Servo IDs: the front legs keep their hip pitch / knee servos; the old hip-yaw servos (6, 5) become
# the back hips; the 2 new servos are 7 and 8 (set with the BusLinker tool before connecting).
IDS = {"LF": {"hip": 3, "knee": 2}, "RF": {"hip": 4, "knee": 1},
       "LH": {"hip": 6, "knee": 7}, "RH": {"hip": 5, "knee": 8}}
DEFAULT_ZERO = {"LF": {"hip": 155.0, "knee": 119.8}, "RF": {"hip": 114.7, "knee": 119.5},
                "LH": {"hip": 119.8, "knee": 120.0}, "RH": {"hip": 119.5, "knee": 120.0}}
L1, LC, PIN_UP = 0.0999, 0.074, 0.015        # m: thigh (hip -> knee), calf (knee -> ankle pin), pin -> sole
HIP_RANGE, KNEE_RANGE = (-34.0, 68.0), (-88.0, 88.0)   # deg, CAD: thigh touches the hip cage below -35 (same as the old front legs)

GAIT = dict(T=0.505, S=0.043, lift=0.022, depth=0.923 * (L1 + LC) + PIN_UP, duty=0.586, gain=0.70,
            x0=0.005, rear_x0=-0.026, steer=0.007, ramp=3.0)
CMD_HZ = 50.0
FALL_DEG = 30.0
MAX_TEMP_C, MIN_VIN_MV = 70, 10500


# ---------------------------------------------------------------- gait (shared by the robot and the sim)
def ik(x, depth_pin):
    """hip and knee (deg) for the ankle pin x forward of and depth_pin below the hip axis (knee behind)"""
    r2 = x * x + depth_pin * depth_pin
    c = max(-1.0, min(1.0, (r2 - L1 * L1 - LC * LC) / (2 * L1 * LC)))
    k = math.acos(c)
    h = math.atan2(x, depth_pin) - math.atan2(LC * math.sin(k), L1 + LC * math.cos(k))
    return math.degrees(h), math.degrees(k)


class Trot:
    def __init__(self, g):
        self.g = g

    def feet(self, t, heading=0.0):
        """foot (x, depth to the sole) under each hip at time t; heading > 0 = turned left"""
        g = self.g
        k = min(1.0, max(0.0, t / (g["ramp"] * g["T"])))
        trim = max(-0.4, min(0.4, g["steer"] * heading + g.get("trim", 0.0)))   # > 0: left legs step longer -> turn right
        u = (t / g["T"]) % 1.0
        out = {}
        for leg in LEGS:
            S = g["S"] * k * (1 + trim * (1 if leg[0] == "L" else -1))
            ph = (u - (0.0 if leg in ("LF", "RH") else 0.5)) % 1.0
            if ph < g["duty"]:
                x, lift = S * (1 - 2 * ph / g["duty"]), 0.0
            else:
                s = (ph - g["duty"]) / (1 - g["duty"])
                x, lift = -S * math.cos(math.pi * s), g["lift"] * k * math.sin(math.pi * s)
            x += g["x0"] if leg[1] == "F" else g["rear_x0"]
            out[leg] = (x, g["depth"] - lift)
        return out

    def joints(self, feet, pitch_err=0.0, roll=0.0):
        """joint angles (deg). pitch_err > 0: nose lower than at the start; roll > 0: leaning RIGHT
        (imu.py). The low side's feet are pushed down by gain mm per degree."""
        out = {}
        for leg, (x, dep) in feet.items():
            fx = 1.0 if leg[1] == "F" else -1.0
            fy = 1.0 if leg[0] == "L" else -1.0
            dep += self.g["gain"] * 0.001 * (pitch_err * fx - roll * fy)
            h, k = ik(x, dep - PIN_UP)
            out[(leg, "hip")] = max(HIP_RANGE[0], min(HIP_RANGE[1], h))
            out[(leg, "knee")] = max(KNEE_RANGE[0], min(KNEE_RANGE[1], k))
        return out


# ---------------------------------------------------------------- the real robot
class RealRobot:
    def __init__(self, cfg, need_imu=True):
        from pylx16a.lx16a import LX16A
        self.LX16A = LX16A
        LX16A.initialize(PORT)
        self.cfg = cfg
        self.servos = {}
        for leg in LEGS:
            for j in ("hip", "knee"):
                s = LX16A(IDS[leg][j], disable_torque=True)      # raises ServoTimeoutError if missing
                s.servo_mode()
                s.set_angle_limits(0, 240)
                s.set_temp_limit(MAX_TEMP_C)
                self.servos[(leg, j)] = s
        self.sensor = None
        if need_imu:
            import imu
            self.imu = imu
            self.sensor = imu.open_imu()
        self.heading = 0.0
        self._last = time.monotonic()

    def servo_angle(self, key, deg):
        leg, j = key
        return self.cfg["zero"][leg][j] + self.cfg["dir"][leg][j] * deg

    def command(self, angles, time_ms):
        for key, deg in angles.items():
            a = max(0.5, min(239.5, self.servo_angle(key, deg)))
            self.servos[key].move(a, time=int(time_ms))

    def torque(self, on):
        for s in self.servos.values():
            try:
                s.enable_torque() if on else s.disable_torque()
            except Exception as e:                                  # keep going: limp as many as possible
                print(f"[torque] {e}")

    def read_angles(self):
        return {k: s.get_physical_angle() for k, s in self.servos.items()}

    def tilt(self):
        """(pitch, roll, heading): pitch > 0 nose down, roll > 0 leaning right, heading > 0 turned left"""
        p, r = self.sensor.update()
        now = time.monotonic()
        dt, self._last = min(0.1, now - self._last), now
        yaw_rate = sum(a * b for a, b in zip(self.sensor.gyro, self.sensor.up))   # deg/s about up
        self.heading += self.cfg.get("yaw_sign", 1.0) * yaw_rate * dt
        return p, r, self.heading

    def health(self):
        for key, s in self.servos.items():
            t, v = s.get_temp(), s.get_vin()
            if t >= MAX_TEMP_C or v < MIN_VIN_MV:
                raise RuntimeError(f"{NAMES[key[0]]} {key[1]} servo: {t} C, {v} mV")

    def sleep_until(self, t_next):
        time.sleep(max(0.0, t_next - time.monotonic()))

    def now(self):
        return time.monotonic()


# ---------------------------------------------------------------- the same code in MuJoCo (Mac)
class SimRobot:
    """quad8.py's model, stepped in real time order (not wall clock). Same tilt conventions as imu.py."""

    def __init__(self, variant=None, delay=0, servo_deg_s=250.0):
        """variant: robot differences (kp, friction, com_x, com_z); delay: commands of latency"""
        sys.path.insert(0, os.path.expanduser("~/Robotics-Studio/sim/mujoco"))
        import mujoco
        import numpy as np
        import quad8
        self.mj, self.np, self.q = mujoco, np, quad8
        des = dict(Lc=LC, hip_x=0.082, hip_y=0.070, ankle=1.0)
        self.m = quad8.load(des, variant or {})
        self.d = mujoco.MjData(self.m)
        self.act = {(n[:2], n[3:]): i for i, n in ((i, self.m.actuator(i).name) for i in range(self.m.nu))}
        self.queue, self.delay, self.speed = [], delay, servo_deg_s
        self.cur = {}
        self.t = 0.0
        self.heading = 0.0

    def place_standing(self, angles):
        for key, deg in angles.items():
            self.d.qpos[self.m.jnt_qposadr[self.m.joint(f"{key[0]}_{key[1]}").id]] = math.radians(deg)
            self.d.ctrl[self.act[key]] = math.radians(deg)
            self.cur[key] = deg
        for z in self.np.arange(0.5, 0.02, -0.0005):
            self.d.qpos[2] = z
            self.mj.mj_forward(self.m, self.d)
            if self.d.ncon:
                self.d.qpos[2] = z + 0.001
                break
        self.mj.mj_forward(self.m, self.d)
        self.start = self.d.qpos[0:2].copy()

    def command(self, angles, time_ms):
        self.queue.append(dict(angles))
        out = self.queue.pop(0) if len(self.queue) > self.delay else self.queue[0]
        for key, deg in out.items():
            step = self.speed / CMD_HZ
            deg = self.cur.get(key, deg) + max(-step, min(step, deg - self.cur.get(key, deg)))
            self.cur[key] = deg
            self.d.ctrl[self.act[key]] = math.radians(deg)

    def tilt(self):
        p, r_left = self.q.tilt(self.d)
        q = self.d.qpos[3:7]
        yaw = math.degrees(math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2)))
        return p, -r_left, yaw                      # imu.py: roll > 0 = leaning right

    def sleep_until(self, t_next):
        while self.d.time < t_next:
            self.mj.mj_step(self.m, self.d)

    def now(self):
        return self.d.time

    def health(self):
        pass

    def torque(self, on):
        pass

    def moved_cm(self):
        return (self.d.qpos[0:2] - self.start) * 100


# ---------------------------------------------------------------- running it
def load_config():
    cfg = {"zero": DEFAULT_ZERO, "dir": {l: {"hip": 1.0, "knee": 1.0} for l in LEGS}, "yaw_sign": 1.0}
    if os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE) as f:
            cfg.update(json.load(f))
    else:
        print(f"[config] {os.path.basename(CONFIG_FILE)} not found: using default zeros. Run --zero first!")
    return cfg


def save_config(cfg):
    with open(CONFIG_FILE, "w") as f:
        json.dump(cfg, f, indent=2)
    print(f"saved {CONFIG_FILE}")


def ramp_to(robot, gait, target, seconds=1.5):
    """move smoothly from the current command to target angles"""
    start = dict(getattr(robot, "last", target))
    n = max(1, int(seconds * CMD_HZ))
    t0 = robot.now()
    for i in range(1, n + 1):
        a = {k: start.get(k, target[k]) + (target[k] - start.get(k, target[k])) * i / n for k in target}
        robot.command(a, 1000 / CMD_HZ * 2)
        robot.last = a
        robot.sleep_until(t0 + i / CMD_HZ)


def run(robot, gait, seconds, stand_only=False, log_path=None):
    trot = Trot(gait)
    stand = trot.joints(Trot({**gait, "S": 0.0, "lift": 0.0}).feet(0.0))
    if isinstance(robot, SimRobot):
        robot.place_standing(stand)
        robot.sleep_until(1.0)
    else:
        print("standing up ...")
        ramp_to(robot, gait, stand, 2.0)
    # ALWAYS: IMU calibration with the robot standing still
    if not isinstance(robot, SimRobot):
        time.sleep(1.0)
        ok, msg, _, _ = robot.imu.calibration_phase(robot.sensor)
        print(msg)
        if not ok:
            raise RuntimeError(msg)
        robot.heading = 0.0
    pitch0 = sum(robot.tilt()[0] for _ in range(10)) / 10
    if stand_only:
        print("standing. Ctrl+C to sit down.")
        while True:
            robot.command(stand, 40)
            robot.sleep_until(robot.now() + 0.2)
    print(f"trotting {seconds:.0f} s: period {gait['T']:.2f} s, stride +-{gait['S'] * 100:.1f} cm, lift {gait['lift'] * 100:.1f} cm "
          f"(ideal speed {2 * gait['S'] / (gait['duty'] * gait['T']) * 100:.0f} cm/s)")
    log = []
    t0 = robot.now()
    next_t, next_health, late = t0, t0 + 2.0, 0
    while True:
        t = robot.now() - t0
        if t >= seconds:
            break
        pitch, roll, heading = robot.tilt()
        if abs(pitch - pitch0) > FALL_DEG or abs(roll) > FALL_DEG:
            raise RuntimeError(f"FALL STOP at {t:.1f} s: pitch {pitch:+.0f}, roll {roll:+.0f}")
        angles = trot.joints(trot.feet(t, heading), pitch - pitch0, roll)
        robot.command(angles, 1000 / CMD_HZ * 2)
        robot.last = angles
        log.append((round(t, 3), round(pitch, 2), round(roll, 2), round(heading, 1)))
        if robot.now() >= next_health:
            robot.health()
            next_health += 2.0
        next_t += 1 / CMD_HZ
        if robot.now() > next_t + 0.01:
            late += 1
        robot.sleep_until(next_t)
    rate = len(log) / max(1e-6, robot.now() - t0)
    print(f"done: {len(log)} commands, {rate:.0f} per second" + (f" ({late} late: the loop is too slow, check CPU load)" if late > len(log) * 0.1 else ""))
    if log_path:
        with open(log_path, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["t", "pitch", "roll", "heading"])
            w.writerows(log)
        print(f"log: {log_path}")
    ramp_to(robot, gait, stand, 0.8)
    return log


def zero_procedure(cfg):
    """limp all servos; you hold every leg straight down (thigh and calf vertical, foot flat); we read them"""
    robot = RealRobot(cfg, need_imu=False)
    robot.torque(False)
    input("All servos are limp. Lift the robot, hold each leg STRAIGHT DOWN (thigh and calf vertical, "
          "foot flat), then press Enter ...")
    ang = robot.read_angles()
    for (leg, j), a in ang.items():
        cfg["zero"][leg][j] = round(a, 1)
        print(f"  {NAMES[leg]:12s} {j:4s}: zero = {a:6.1f} servo deg")
        if not 40 <= a <= 200:
            print(f"    WARNING: far from the servo centre (120): re-seat the horn so the joint has room both ways")
    save_config(cfg)


def check_procedure(cfg):
    """lifted: each joint moves +10 deg; + must move the foot FORWARD"""
    robot = RealRobot(cfg, need_imu=False)
    stand = {(l, j): 0.0 for l in LEGS for j in ("hip", "knee")}
    robot.torque(True)
    robot.command(stand, 1000)
    time.sleep(1.2)
    for leg in LEGS:
        for j in ("hip", "knee"):
            robot.command({**stand, (leg, j): 10.0}, 400)
            time.sleep(0.6)
            ans = input(f"{NAMES[leg]} {j}: did the FOOT move FORWARD? [y/n] ").strip().lower()
            if ans.startswith("n"):
                cfg["dir"][leg][j] *= -1
                print("   flipped")
            robot.command(stand, 400)
            time.sleep(0.6)
    import imu
    robot.sensor = imu.open_imu()
    input("Now turn the robot LEFT (counter-clockwise seen from above) by about 90 deg, then press Enter ...")
    h = 0.0
    t_end = time.monotonic() + 3.0
    print("turn it now (3 s) ...")
    while time.monotonic() < t_end:
        h = robot.tilt()[2]
        time.sleep(0.02)
    cfg["yaw_sign"] = cfg.get("yaw_sign", 1.0) * (1.0 if h > 0 else -1.0)
    print(f"heading read {h:+.0f} deg -> yaw_sign {cfg['yaw_sign']:+.0f}")
    robot.torque(False)
    save_config(cfg)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--seconds", type=float, default=15.0)
    ap.add_argument("--speed", type=float, default=1.0, help="stride scale (0.5..1.2)")
    ap.add_argument("--period", type=float, help="seconds per step cycle (default 0.505)")
    ap.add_argument("--gain", type=float, help="IMU levelling, mm per degree (default 0.7; 0 = off)")
    ap.add_argument("--steer", type=float, help="heading hold per degree (default 0.007; 0 = off)")
    ap.add_argument("--trim", type=float, default=0.0, help="fixed steering: + turns right")
    ap.add_argument("--front-x", type=float, help="front feet offset forward, m (default 0.005)")
    ap.add_argument("--back-x", type=float, help="back feet offset forward, m (default -0.026)")
    ap.add_argument("--stand", action="store_true")
    ap.add_argument("--zero", action="store_true")
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--sim", action="store_true", help="run in MuJoCo instead of the robot")
    ap.add_argument("--log", help="CSV log file")
    a = ap.parse_args()
    gait = dict(GAIT)
    gait["S"] *= a.speed
    for k, v in (("T", a.period), ("gain", a.gain), ("steer", a.steer), ("x0", a.front_x), ("rear_x0", a.back_x)):
        if v is not None:
            gait[k] = v
    gait["trim"] = a.trim
    cfg = load_config()
    if a.zero:
        return zero_procedure(cfg)
    if a.check:
        return check_procedure(cfg)
    if a.sim:
        robot = SimRobot()
        run(robot, gait, a.seconds)
        mv = robot.moved_cm()
        print(f"sim: moved {mv[0]:+.1f} cm forward, {mv[1]:+.1f} cm sideways = {mv[0] / a.seconds:.1f} cm/s")
        return
    robot = RealRobot(cfg)
    try:
        robot.torque(True)
        run(robot, gait, a.seconds, stand_only=a.stand,
            log_path=a.log or os.path.join(HERE, time.strftime("quad_log_%Y%m%d_%H%M%S.csv")))
    except KeyboardInterrupt:
        print("\nstopped")
    except Exception as e:
        print(f"\nSTOPPED: {e}")
    finally:
        try:
            robot.command(Trot(gait).joints(Trot({**gait, "S": 0.0, "lift": 0.0}).feet(0.0)), 600)
            time.sleep(0.7)
        except Exception:
            pass
        robot.torque(False)
        print("all limp")


if __name__ == "__main__":
    main()
