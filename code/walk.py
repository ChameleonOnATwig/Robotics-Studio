"""
walk.py - makes the two-legged robot walk (2 legs x 3 LX-16A servos), with optional
IMU balance and data recording.

HOW TO RUN (in Terminal, inside the project folder):
    python walk.py                                 # walk with both legs
    python walk.py left                            # only the left leg (e.g. before the right is built)
    python walk.py --seconds 20                    # stop automatically after 20 seconds
    python walk.py left --lean-knee 8              # override the lean for one run (see LEAN below)
    python walk.py --double-support 0.5            # keep both feet down longer (see DOUBLE_SUPPORT)
    python walk.py --no-imu --stand --seconds 10   # hold the standing pose only (tune LEAN)
    python walk.py --step-time 2 --swing 8 --sway 0   # tune the gait for one run
    python walk.py --backward                      # walk backwards (the step cycle runs in reverse)
  Keyframe walking (you pose the leg by hand, the robot blends between the poses):
    python walk.py --record stand                  # save the current pose as 'stand'
    python walk.py --keyframes stand,mid,strike    # walk by cycling through saved poses
    python walk.py --sequence a,b,c,d --step-time 8   # play whole-robot poses in order (both legs as recorded)
  IMU (MPU6050, see imu.py):
    python walk.py --balance                       # use the IMU to adjust the crouch for balance
    python walk.py left --balance-test             # stand still and only balance: tilt it by hand
    python walk.py left --simulate-imu             # pretend IMU, for testing on a Mac
    python walk.py --no-imu                        # walk without the IMU
  Every run with the IMU saves its data to logs/walk_<date>_<time>.csv.
  Stop any time with Control+C: the robot returns to standing, then goes limp.
  The robot's state (walking, fault, stopped, tilt) is written to robot_state.json
  a few times a second, so eyes.py can show matching expressions on the screen.

WHERE SETTINGS LIVE
  leg.py  : PORT, the LEFT leg's calibrated JOINTS, and the safety limits
  walk.py : the RIGHT leg's JOINTS, gait timing, lean, double support, IMU balance
  imu.py  : how the IMU is mounted and calibrated
Keep leg.py and imu.py in the same folder as this file.

HOW THE WALK WORKS
  Each step is a repeating cycle. A "phase" goes from 0 to 2*pi once per step, like the
  hand of a clock. Every joint's angle is worked out from the phase each loop:
      angle = standing angle (+ lean) + swing * sin(phase) + lift * (foot-lift amount)
              + sway * cos(phase)
  The two legs run the same cycle half a step apart, so one foot is down while the
  other steps.

EXCEPTION HANDLING is organised in layers, from outside to inside:
  Layer 0  settings typos                     -> caught before anything moves
  Layer 1  USB serial port, then the IMU      -> clear message saying what to check
  Layer 2  finding the servos                 -> names the joint that isn't answering
  Layer 3  the walking loop                   -> any problem triggers a SAFE SHUTDOWN
  Plus: a dropped SSH connection or a `kill` is treated like Control+C, so the
  safe shutdown still runs.
"""
import argparse               # reads options like --seconds and --balance from the command line
import csv                    # writes the IMU data file
import json                   # writes robot_state.json for the eyes on the screen
import os                     # file paths (to save logs next to this file)
import signal                 # catches "connection dropped" / "kill" signals
import sys                    # sys.exit() ends the program with a message
import time                   # time.sleep() and time.monotonic() (a clock that never jumps)
from math import sin, cos, pi, copysign  # smooth, repeating step motions; copysign keeps a sign

import imu  # our MPU6050 tilt sensor code (imu.py)
import leg  # our settings: PORT, left-leg JOINTS, MAX_TEMP_C, MIN_VIN_MV, MAX_RETRIES, STEP_DT

# The servo library. Each exception type means a different kind of problem,
# so the code can react to each one differently.
from pylx16a.lx16a import (
    LX16A,               # one object per servo; LX16A(4) talks to the servo with ID 4
    ServoError,          # base class: catching this catches all four below
    ServoTimeoutError,   # servo didn't answer (unplugged, no power, wrong ID)
    ServoChecksumError,  # servo's reply was garbled (electrical noise)
    ServoArgumentError,  # we asked for an impossible value, e.g. angle outside limits
    ServoLogicalError,   # wrong state, e.g. move() while torque (motor power) is off
)

# =====================================================================================
# SETTINGS
# =====================================================================================

# ---------------- Right leg ----------------
# Same fields as JOINTS in leg.py. IDs must be different from the left leg's.
# The hip yaw moves the leg side to side, so its swing stays 0 for forward walking.
# If the right leg is mounted as a mirror image of the left, its joints may turn the
# opposite way: flip the sign of swing or lift for any joint that moves backwards.
RIGHT_JOINTS = {
    # IDs checked on the robot 2026-12-14 (each servo moved and identified).
    # knee = the calf servo. neutral = the zero pose (leg straight down, foot flat, pointing
    # forward), read 2026-12-14; limits: +-60 deg hip_yaw; hip_pitch -52..+70 and knee -40..+52 (room for the -28/+28
    # crouch + 8 swing + 3 lift + 12 balance correction).
    # hip_yaw and knee: horns re-seated 2026-12-14, so their zero pose is the servo centre.
    # Directions (checked 2026-12-14, same on both legs): +hip_pitch and +knee move the foot
    # FORWARD; +hip_yaw moves the leg to the robot's LEFT. Gait from the PyBullet sim: the knee
    # swings opposite the hip pitch so the calf stays vertical and the foot flat (no ankle).
    "hip_yaw":   {"id": 5, "limits": (59.5, 179.5), "neutral": 119.5, "swing": 0,  "lift": 0, "sway": -3},
    "hip_pitch": {"id": 4, "limits": (62.7, 184.7), "neutral": 114.7, "swing": 8,  "lift": 3},
    "knee":      {"id": 1, "limits": (79.5, 171.5), "neutral": 119.5,  "swing": -8, "lift": 0},
}

# Both legs' settings in one place: the left leg's come from leg.py.
LEGS = {"left": leg.JOINTS, "right": RIGHT_JOINTS}

# The legs run the same step cycle, half a cycle (pi) apart: while one foot lifts and
# swings forward, the other stays on the ground and pushes back, so one foot is always down.
PHASE_OFFSET = {"left": 0.0, "right": pi}

# From the MuJoCo gait search (sim/mujoco/gait_search.py, 2026-12-14): without these the feet never
# leave the floor and the robot shuffles in place.
# SHORTEN: degrees of extra crouch on the SWINGING leg (hip_pitch -, knee +, calf stays vertical),
#          which pulls that foot off the floor. Applied with the same timing as "lift".
# SWAY_PHASE: degrees to shift the side sway earlier (+), so the weight is on the other foot
#          before this one lifts.
SHORTEN = 0.0
SWAY_PHASE = 0.0

# ---------------- Gait settings ----------------
STEP_TIME = 3.0          # seconds for one full step cycle (bigger = slower walking)
RAMP_STEPS = 2           # ease in over the first 2 cycles instead of starting at full stride
STEP_DT = leg.STEP_DT    # seconds per loop (from leg.py): a new position 20 times a second
HEALTH_EVERY = 20        # check temperature/voltage every N loops (~once per second)

# Lean: degrees added to each joint's standing angle, on both legs, for the whole walk.
# Use it to shift the weight forward if the robot tips backward (or back if it tips forward).
# The knee (calf) shifts the weight forward/back; the hip yaws move the legs side to side,
# so a hip yaw lean tilts the robot sideways. Which sign is "forward" depends on how the servo is mounted:
# try +5, and if the robot tips back MORE, use -5.
# Can be overridden for one run with --lean-hip-yaw / --lean-hip-pitch / --lean-knee.
# 2026-12-14: standing pose tuned on the floor (it fell backward at zero and at a 16 deg
# crouch): hip_pitch -24 with knee +24, equal and opposite so the calves stay vertical and
# the feet flat. A deeper crouch moves the weight forward. Changing only the hip tips the feet.
LEAN = {"hip_yaw": 0, "hip_pitch": -24, "knee": 24}   # stands with the battery OFF the robot (was -28/+28 with it on the back)

# Double support: how much of each step BOTH feet stay on the ground, from 0 to 0.9.
#   0   = a foot is always lifting (fastest, least stable)
#   0.3 = feet lift only in the middle of each swing; both are down around the change-over
# Higher is steadier but leaves less time for the foot to clear the ground: if the foot
# starts scuffing, lower this or raise the hip pitch's lift. Override with --double-support.
DOUBLE_SUPPORT = 0.3

# ---------------- IMU: data recording, fall protection, balance ----------------
USE_IMU = True       # look for the IMU at startup (if it's missing, walk without it unless --balance)
FALL_ANGLE = 30      # stop safely if the body tilts more than this many degrees (any direction)
LOG_DIR = "logs"     # where the IMU data files are saved
KEYFRAME_FILE = "keyframes.json"   # poses saved by --record, next to this file

# Balance (only active with --balance): when the body tilts, lean the joints to push it back.
#   correction = -(gain * tilt + damping * tilting speed), limited to max_correction
# "gain" reacts to HOW FAR it's tilted; "damping" reacts to HOW FAST it's tilting,
# which stops the correction overshooting and wobbling.
BALANCE = {
    "target_pitch": -8.0,   # body pitch in the balanced standing pose (measured 2026-12-14);
                            # leaning further back than this makes it crouch deeper
    "pitch_gain": 0.8,      # crouch degrees per degree of forward/back tilt (0.5 was a bit weak)
    "pitch_damping": 0.03,  # crouch degrees per degree/second of tilting (calms overshoot)
    "roll_gain": 0.0,       # hip yaw degrees per degree of sideways tilt (0 = off until you use them)
    "roll_damping": 0.0,
    "max_correction": 12,   # never correct a joint by more than this many degrees
}
# Forward/back balance uses the CROUCH: hip_pitch -c together with knee +c (equal and opposite,
# so the feet stay flat). A deeper crouch moved the weight FORWARD when tuning the standing pose
# (2026-12-14), so leaning back -> crouch deeper. Sideways balance uses the hip yaws.
# +1 / -1 per leg flips a direction if --balance-test shows it pushing the wrong way.
BALANCE_DIRECTION = {"left": {"crouch": 1, "hip_yaw": 1}, "right": {"crouch": 1, "hip_yaw": 1}}

# ---------------- Screen: share the robot's state with eyes.py ----------------
SHARE_STATE = True               # write robot_state.json for the eyes (False = don't)
STATE_FILE = "robot_state.json"  # saved next to this file; eyes.py reads the same file


# =====================================================================================
# SAFETY HELPERS
# =====================================================================================

def _stop_on_signal(signum, frame):
    """A closed SSH session (SIGHUP) or a `kill` (SIGTERM) would normally end the program
    instantly, skipping the safe shutdown. Treat them like Control+C instead.
    After a lost connection there's no screen to print to, so messages go to a log file
    (walk_last_run.log) that you can read when you reconnect."""
    if signum == signal.SIGHUP:
        log = open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "walk_last_run.log"), "w")
        sys.stdout = sys.stderr = log         # send all further messages to the file
        print("Connection to the terminal was lost; stopping safely.")
    raise KeyboardInterrupt                   # the walking loop handles this like Control+C


class RobotFault(Exception):
    """Our own exception for 'the robot cannot continue safely'
    (overheating, low voltage, a servo or the IMU stopped working, tipped too far)."""


def joint_name(servo_id):
    """'servo 1 (right knee)' instead of just 'servo 1', so you know which cable to check."""
    for leg_name, joints in LEGS.items():
        for joint, cfg in joints.items():
            if cfg["id"] == servo_id:
                return f"servo {servo_id} ({leg_name} {joint})"
    return f"servo {servo_id}"                # an ID that isn't in either leg's settings


def check_config():
    """Layer 0: catch typos in either leg's settings before anything moves.
    Raises ValueError with a message saying exactly what is wrong."""
    # Every servo on BOTH legs needs its own ID, or two servos would answer one command.
    ids = [cfg["id"] for joints in LEGS.values() for cfg in joints.values()]
    duplicates = sorted({i for i in ids if ids.count(i) > 1})
    if duplicates:
        raise ValueError(f"servo ID(s) {duplicates} used more than once. "
                         "Every joint on both legs needs its own ID.")
    # Limits must be a real range the servo can reach, with the standing angle inside it.
    for leg_name, joints in LEGS.items():
        for joint, cfg in joints.items():
            lo, hi = cfg["limits"]
            if not 0 <= lo < hi <= 240:
                raise ValueError(f"{leg_name} {joint}: limits must satisfy 0 <= low < high <= 240 "
                                 f"(got {lo}, {hi})")
            if not lo <= cfg["neutral"] <= hi:
                raise ValueError(f"{leg_name} {joint}: neutral {cfg['neutral']} is outside "
                                 f"its limits {lo}-{hi}")
    # Gait and IMU settings must be sensible numbers.
    if STEP_TIME <= 0:
        raise ValueError("STEP_TIME must be greater than 0")
    if not 0 <= DOUBLE_SUPPORT <= 0.9:
        raise ValueError(f"DOUBLE_SUPPORT must be between 0 and 0.9 (got {DOUBLE_SUPPORT})")
    if not 5 <= FALL_ANGLE <= 80:
        raise ValueError(f"FALL_ANGLE should be between 5 and 80 degrees (got {FALL_ANGLE})")
    if not 0 <= BALANCE["max_correction"] <= 30:
        raise ValueError("BALANCE max_correction should be between 0 and 30 degrees")
    for leg_name, dirs in BALANCE_DIRECTION.items():
        for joint, d in dirs.items():
            if d not in (1, -1):
                raise ValueError(f"BALANCE_DIRECTION {leg_name} {joint} must be 1 or -1 (got {d})")
    # The standing angle PLUS the lean must still be inside each joint's limits.
    for leg_name, joints in LEGS.items():
        for joint, cfg in joints.items():
            stance = cfg["neutral"] + LEAN.get(joint, 0)
            lo, hi = cfg["limits"]
            if not lo <= stance <= hi:
                raise ValueError(f"{leg_name} {joint}: standing angle {cfg['neutral']} + lean "
                                 f"{LEAN.get(joint, 0)} = {stance} is outside its limits {lo}-{hi}. "
                                 "Use a smaller lean.")


# =====================================================================================
# THE ROBOT
# =====================================================================================

class Robot:
    """Everything the program can do with the legs: set up the servos, move a joint
    safely, check servo health, put the legs at a point in the step, shut down safely."""

    def __init__(self, leg_names):
        """Layer 2: find and configure every servo on the chosen legs. Can raise
        ServoTimeoutError (a servo didn't answer) - main() turns that into a clear message."""
        # Connect to every servo LIMP (torque off) first. If one is missing, the ones
        # already found aren't left stiff and holding position when the program exits.
        self.joints = {}  # "left hip_yaw" -> (servo, cfg, phase offset, standing angle incl. lean)
        for leg_name in leg_names:
            for joint, cfg in LEGS[leg_name].items():
                servo = LX16A(cfg["id"], disable_torque=True)
                stance = cfg["neutral"] + LEAN.get(joint, 0)   # standing angle + lean
                self.joints[f"{leg_name} {joint}"] = (servo, cfg, PHASE_OFFSET[leg_name], stance)

        for servo, cfg, _, _ in self.joints.values():
            servo.servo_mode()                    # in case a servo was left in motor mode
            servo.set_angle_limits(*cfg["limits"])        # the servo itself also enforces the limits
            servo.set_temp_limit(leg.MAX_TEMP_C)          # the servo protects itself above this
            servo.set_led_error_triggers(True, True, True)  # LED flashes on temp/voltage/stall

        # The servo stores limits in its own units (34 deg is kept as 34.08 deg),
        # so clamp to the limits it actually holds.
        self.limits = {name: s.get_angle_limits() for name, (s, _, _, _) in self.joints.items()}
        self.warned = set()  # joints that already printed a clamp warning

        # Every servo answered and is configured: now it's safe to power them up.
        for servo, _, _, _ in self.joints.values():
            servo.enable_torque()

    # ---------- Exception-handling helpers ----------
    def _with_retry(self, func):
        """Call a servo reading (like get_temp). A single failed reading is usually a
        glitch, so try again; only MAX_RETRIES failures in a row count as a real fault.
        This is how an unplugged servo is detected while walking."""
        for attempt in range(1, leg.MAX_RETRIES + 1):
            try:
                return func()                     # success: hand back the reading
            except (ServoTimeoutError, ServoChecksumError) as e:
                if attempt == leg.MAX_RETRIES:
                    # "from e" keeps the original error attached for debugging.
                    raise RobotFault(f"{joint_name(e.id_)} failed {leg.MAX_RETRIES} reads "
                                     f"in a row ({type(e).__name__})") from e
                time.sleep(0.01)                  # short pause before trying again

    def move_joint(self, name, angle, time_ms=0):
        """Move one joint (e.g. 'left hip_pitch') to an angle over time_ms milliseconds,
        never outside its limits."""
        servo, _, _, _ = self.joints[name]
        lo, hi = self.limits[name]
        clamped = max(lo, min(hi, angle))   # the library raises on out-of-range angles
        if abs(clamped - angle) > 0.5 and name not in self.warned:
            self.warned.add(name)           # warn once per joint, not every loop
            print(f"[warn] {name}: target {angle:.1f} is past its limit, clamped to {clamped:.1f} "
                  "(this joint is hitting its limit; further warnings hidden)")
        try:
            servo.move(clamped, time=int(time_ms))
        except ServoLogicalError:
            # Most common cause: torque is disabled. Recover once; otherwise re-raise.
            if servo.is_torque_enabled():
                raise
            print(f"[warn] {name}: torque was off, re-enabling")
            servo.enable_torque()
            servo.move(clamped, time=int(time_ms))

    def check_health(self):
        """Read every servo's temperature and voltage; raise RobotFault if one is unsafe
        or has stopped answering."""
        for name, (servo, _, _, _) in self.joints.items():
            temp = self._with_retry(servo.get_temp)   # degrees C
            vin = self._with_retry(servo.get_vin)     # millivolts
            if temp >= leg.MAX_TEMP_C:
                raise RobotFault(f"{name} servo overheating: {temp} C")
            if vin < leg.MIN_VIN_MV:
                raise RobotFault(f"{name} servo low voltage: {vin} mV")

    # ---------- Motion ----------
    def go_neutral(self, time_ms=1000):
        """Move every joint to its standing angle (including lean), slowly, then wait."""
        for name, (_, _, _, stance) in self.joints.items():
            self.move_joint(name, stance, time_ms)
        time.sleep(time_ms / 1000)                # let the move finish

    def pose(self, phase, amount, time_ms, corrections=None, frames=None):
        """Put every joint at its point in the step cycle.
        swing * sin  : forward/back motion over the whole cycle
        lift  * cos+ : extra bend only during the middle of the forward swing (lifts the foot)
        sway  * cos  : side-to-side weight shift (hip_yaw): the body moves over the standing
                       foot while the other foot swings, so the swinging foot unloads and lifts.
                       The right leg's phase is offset by pi, so its sway has the opposite sign.
        amount       : 0..1, scales the motion so walking eases in smoothly.
        The lift starts only once cos passes DOUBLE_SUPPORT, so around each change-over
        (when the legs are at the ends of their swing) both feet are on the ground.
        corrections  : extra degrees per joint from the IMU balance (not scaled by amount).
        frames       : keyframe walking (--keyframes): blend between the recorded poses
                       instead of the sine gait."""
        corrections = corrections or {}           # no balance corrections -> empty
        for name, (_, cfg, offset, stance) in self.joints.items():
            # the right leg is half a cycle behind (not in --sequence: whole-robot poses, in order)
            p = phase if frames and "left" in frames[0] else phase + offset
            if frames:
                side, joint = name.split()
                target = cfg["neutral"] + keyframe_angle(frames, side, joint, p)
                self.move_joint(name, stance + amount * (target - stance) + corrections.get(name, 0.0), time_ms)
                continue
            # 0 for most of the cycle; rises to 1 only in the middle of the forward swing
            lift_amount = max(0.0, (cos(p) - DOUBLE_SUPPORT) / (1 - DOUBLE_SUPPORT))
            joint = name.split()[1]
            motion = (cfg["swing"] * sin(p) + cfg["lift"] * lift_amount
                      + cfg.get("sway", 0) * cos(p + SWAY_PHASE * pi / 180)
                      + {"hip_pitch": -1, "knee": 1}.get(joint, 0) * SHORTEN * lift_amount)
            self.move_joint(name, stance + amount * motion + corrections.get(name, 0.0), time_ms)

    def shutdown(self):
        """Safe shutdown: return to standing, then turn torque off so the legs go limp.
        ALWAYS runs (called from a 'finally' block). Each step has its own try/except,
        so one failure can't stop the steps after it."""
        print("Shutting down...")
        try:
            self.go_neutral(800)
        except KeyboardInterrupt:
            print("[shutdown] skipping neutral pose")  # a 2nd Ctrl+C must not skip torque-off
        except (ServoError, OSError) as e:
            print(f"[shutdown] couldn't reach neutral: {e}")
        all_off = True                            # becomes False if any servo can't be reached
        for name, (servo, _, _, _) in self.joints.items():
            try:
                if servo.is_torque_enabled():
                    servo.disable_torque()
            except (ServoError, OSError) as e:
                all_off = False
                print(f"[shutdown] couldn't disable {name} torque: {e}")
        if all_off:
            print("All joints limp. Done.")
        else:
            # The program couldn't reach some servo, so it can't promise the robot is safe.
            print("WARNING: torque may still be ON. Switch off the servo power now!")


# =====================================================================================
# KEYFRAME WALKING: poses you set by hand, recorded with --record
# =====================================================================================

def keyframe_path():
    return os.path.join(os.path.dirname(os.path.abspath(__file__)), KEYFRAME_FILE)


def load_keyframes(names):
    """The LEFT leg's angles (degrees from zero) for each named pose, in order. Both legs
    play these: the joints turn the same way on both legs (checked 2026-12-14), except
    the hip_yaw, which keyframe_angle mirrors for the right leg."""
    try:
        with open(keyframe_path()) as f:
            saved = json.load(f)
    except (OSError, ValueError) as e:
        raise ValueError(f"can't read {KEYFRAME_FILE} ({e}). Record poses first with --record NAME.")
    missing = [n for n in names if n not in saved]
    if missing:
        raise ValueError(f"no recorded pose named {missing} in {KEYFRAME_FILE} "
                         f"(recorded: {', '.join(saved) or 'none'})")
    if len(names) < 2:
        raise ValueError("--keyframes needs at least 2 poses, e.g. stand,mid,strike")
    return [saved[n]["left"] for n in names]


def load_sequence(names):
    """--sequence: whole-robot poses (both legs exactly as recorded), played in this order."""
    try:
        with open(keyframe_path()) as f:
            saved = json.load(f)
    except (OSError, ValueError) as e:
        raise ValueError(f"can't read {KEYFRAME_FILE} ({e}). Record poses first with --record NAME.")
    missing = [n for n in names if n not in saved]
    if missing:
        raise ValueError(f"no recorded pose named {missing} in {KEYFRAME_FILE} "
                         f"(recorded: {', '.join(saved) or 'none'})")
    if len(names) < 2:
        raise ValueError("--sequence needs at least 2 poses")
    return [saved[n] for n in names]


def keyframe_angle(frames, side, joint, p):
    """Angle (degrees from zero) at phase p: the poses are spread evenly around one step
    cycle and blended smoothly (ease in and out) from each pose to the next.
    frames: left-leg poses (--keyframes: the right leg mirrors them half a cycle later) or
    whole-robot poses with "left"/"right" (--sequence: each leg plays its own recorded angles)."""
    n = len(frames)
    u = (p % (2 * pi)) / (2 * pi) * n             # 0..n around the cycle
    i = int(u) % n
    f = (1 - cos(pi * (u - int(u)))) / 2          # smooth 0 -> 1 between pose i and i+1
    if "left" in frames[0]:
        a, b = frames[i][side][joint], frames[(i + 1) % n][side][joint]
        return a + (b - a) * f
    a, b = frames[i][joint], frames[(i + 1) % n][joint]
    angle = a + (b - a) * f
    return -angle if side == "right" and joint == "hip_yaw" else angle


def record_pose(name):
    """--record NAME: read every joint and save the pose (degrees from each joint's zero) in
    keyframes.json under NAME. It doesn't change any servo's torque, so a leg can stay stiff
    while you pose the other (limp) one by hand."""
    pose = {}
    for side, joints in LEGS.items():
        pose[side] = {}
        for joint, cfg in joints.items():
            servo = LX16A(cfg["id"])                         # reading only: torque unchanged
            pose[side][joint] = round(servo.get_physical_angle() - cfg["neutral"], 1)
    try:
        with open(keyframe_path()) as f:
            saved = json.load(f)
    except (OSError, ValueError):
        saved = {}
    saved[name] = pose
    with open(keyframe_path(), "w") as f:
        json.dump(saved, f, indent=1)
    for side in pose:
        print(f"  {side:5s}: " + "  ".join(f"{j} {v:+.1f}" for j, v in pose[side].items()))
    for side, joints in LEGS.items():
        for joint, cfg in joints.items():
            lo, hi = cfg["limits"]
            if not lo <= cfg["neutral"] + pose[side][joint] <= hi:
                print(f"  [warn] {side} {joint} {pose[side][joint]:+.1f} is outside its limits "
                      f"({lo - cfg['neutral']:+.0f}..{hi - cfg['neutral']:+.0f}): playback would stop it at the limit")
    print(f"Saved pose '{name}' in {KEYFRAME_FILE} (degrees from zero). Recorded: {', '.join(saved)}")


# =====================================================================================
# IMU BALANCE AND DATA RECORDING
# =====================================================================================

def balance_corrections(sensor, joint_names):
    """How much to deepen the crouch (forward/back tilt) and turn the hip yaws (sideways tilt)
    to push the body back toward upright. Returns ({joint name: degrees}, crouch, hip_yaw)."""
    b = BALANCE
    lim = b["max_correction"]
    # Leaning back (pitch < target) -> positive crouch: crouch deeper, which moves the weight
    # forward; leaning forward -> less crouch. The faster it's tipping, the harder it pushes.
    crouch = -(b["pitch_gain"] * (sensor.pitch - b["target_pitch"]) + b["pitch_damping"] * sensor.pitch_rate)
    hip = -(b["roll_gain"] * sensor.roll + b["roll_damping"] * sensor.roll_rate)
    crouch, hip = max(-lim, min(lim, crouch)), max(-lim, min(lim, hip))   # cap both corrections
    corrections = {}
    for name in joint_names:
        leg_name, joint = name.split()            # "left knee" -> "left", "knee"
        c = crouch * BALANCE_DIRECTION[leg_name]["crouch"]
        if joint == "hip_pitch":
            corrections[name] = -c                # deeper crouch = hip pitch more negative
        elif joint == "knee":
            corrections[name] = c                 # ... and knee more positive, feet stay flat
        elif joint == "hip_yaw":
            corrections[name] = hip * BALANCE_DIRECTION[leg_name]["hip_yaw"]
    return corrections, crouch, hip


class DataLog:
    """Saves one row of IMU data per loop to a CSV file (opens in Excel / Google Sheets).
    A problem writing the file (disk full, folder missing) must never stop the robot
    mid-step, so write errors switch logging off with a warning instead."""

    # The column headings in the file, in order.
    COLUMNS = ["time_s", "phase_deg", "step_amount", "pitch_deg", "roll_deg",
               "pitch_rate_dps", "roll_rate_dps", "accel_x_g", "accel_y_g", "accel_z_g",
               "gyro_x_dps", "gyro_y_dps", "gyro_z_dps", "crouch_correction_deg", "hip_yaw_correction_deg"]

    def __init__(self):
        """Create logs/walk_<date>_<time>.csv next to this file and write the headings."""
        folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), LOG_DIR)
        os.makedirs(folder, exist_ok=True)        # make the logs folder if it isn't there yet
        self.path = os.path.join(folder, time.strftime("walk_%Y-%m-%d_%H-%M-%S.csv"))
        self.file = open(self.path, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(self.COLUMNS)
        self.rows = 0                             # how many data rows have been written

    def write(self, t, phase, amount, sensor, knee, hip):
        """Add one row: the time, where we are in the step, and everything the IMU measured."""
        if self.file is None:                     # logging was switched off after an error
            return
        try:
            self.writer.writerow([f"{t:.3f}", f"{phase * 180 / pi:.1f}", f"{amount:.2f}",
                                  f"{sensor.pitch:.2f}", f"{sensor.roll:.2f}",
                                  f"{sensor.pitch_rate:.2f}", f"{sensor.roll_rate:.2f}",
                                  *(f"{v:.3f}" for v in sensor.accel), *(f"{v:.2f}" for v in sensor.gyro),
                                  f"{knee:.2f}", f"{hip:.2f}"])
            self.rows += 1
            if self.rows % 20 == 0:
                self.file.flush()   # save regularly so a crash or power cut keeps the data
        except OSError as e:
            print(f"[warn] couldn't write the data log ({e}); logging switched off, still walking.")
            self.close()

    def close(self):
        """Close the file (safe to call more than once)."""
        if self.file is not None:
            try:
                self.file.close()
            except OSError:
                pass
            self.file = None


class StateFile:
    """Writes robot_state.json a few times a second so eyes.py (the face on the screen)
    can show what the robot is doing. Like the data log, a problem writing it must never
    stop the robot, so errors just switch it off with one warning."""

    def __init__(self):
        self.path = os.path.join(os.path.dirname(os.path.abspath(__file__)), STATE_FILE)
        self.on = SHARE_STATE
        self.mode = None            # last mode written
        self.since = time.time()    # when the current mode started
        self.last = 0.0             # when the file was last written

    def write(self, mode, pitch=None, roll=None, message="", force=False):
        """Save the state. Writes at most 5 times a second unless force=True (used for
        important changes like a fault, so the eyes react straight away)."""
        if not self.on:
            return
        now = time.time()
        if mode != self.mode:
            self.mode, self.since, force = mode, now, True      # a new mode is always written
        if not force and now - self.last < 0.2:
            return
        self.last = now
        data = {"mode": mode, "pitch": pitch, "roll": roll, "message": message,
                "time": now, "since": self.since}
        temp = self.path + ".tmp"
        try:
            with open(temp, "w") as f:
                json.dump(data, f)
            os.replace(temp, self.path)   # swap in the whole file at once, so eyes.py never reads half
        except OSError as e:
            print(f"[warn] couldn't write {STATE_FILE} ({e}); the eyes won't follow the robot this run.")
            self.on = False


# =====================================================================================
# MAIN PROGRAM
# =====================================================================================

def main():
    """Read the command-line options, set everything up layer by layer, then walk
    until stopped. Whatever happens, the safe shutdown runs at the end."""

    # ---------- Command-line options ----------
    parser = argparse.ArgumentParser(description="Walk the two-legged robot.")
    parser.add_argument("legs", nargs="?", default="both", choices=["both", "left", "right"],
                        help="which legs to use (default: both)")
    parser.add_argument("--seconds", type=float, default=None,
                        help="stop automatically after this many seconds")
    parser.add_argument("--double-support", type=float, default=None, metavar="FRACTION",
                        help="how much of each step both feet stay down, 0 to 0.9 "
                             "(overrides DOUBLE_SUPPORT for this run)")
    parser.add_argument("--balance", action="store_true",
                        help="use the IMU to adjust the crouch (and hip yaws, if roll_gain is set) for balance")
    parser.add_argument("--gain", type=float, default=None, metavar="G",
                        help="balance: crouch degrees per degree of tilt (overrides pitch_gain)")
    parser.add_argument("--damping", type=float, default=None, metavar="D",
                        help="balance: crouch degrees per degree/second of tilting (overrides pitch_damping)")
    parser.add_argument("--backward", action="store_true",
                        help="walk backwards: the step cycle runs in reverse, so each foot lifts while moving back")
    parser.add_argument("--record", metavar="NAME",
                        help="save the current pose (set by hand) as NAME, then exit; torque is left as it is")
    parser.add_argument("--sequence", metavar="NAMES",
                        help="play recorded whole-robot poses in order, e.g. stand,shift_r,lift_l,... "
                             "(--step-time = time for the whole sequence)")
    parser.add_argument("--keyframes", metavar="NAMES",
                        help="walk by blending recorded poses, e.g. stand,mid,strike")
    parser.add_argument("--stand", action="store_true",
                        help="don't step: hold the standing pose (zero + LEAN), e.g. to tune LEAN")
    parser.add_argument("--balance-test", action="store_true",
                        help="don't step: hold the standing pose and only balance, to check directions")
    imu_choice = parser.add_mutually_exclusive_group()   # can't use both of these at once
    imu_choice.add_argument("--no-imu", action="store_true", help="walk without the IMU")
    imu_choice.add_argument("--simulate-imu", action="store_true",
                            help="use a pretend IMU (for testing on a Mac)")
    for joint in LEAN:                            # --lean-hip-yaw, --lean-hip-pitch, --lean-knee
        parser.add_argument(f"--lean-{joint.replace('_', '-')}", type=float, default=None, metavar="DEG",
                            help=f"lean for the {joint}, in degrees (overrides LEAN for this run)")
    parser.add_argument("--step-time", type=float, default=None, metavar="SEC",
                        help="seconds per step cycle (overrides STEP_TIME for this run)")
    parser.add_argument("--swing", type=float, default=None, metavar="DEG",
                        help="hip_pitch swing in degrees, knee swings the opposite way (both legs)")
    parser.add_argument("--shorten", type=float, default=None, metavar="DEG",
                        help="extra crouch of the swinging leg, lifts its foot (overrides SHORTEN)")
    parser.add_argument("--sway-phase", type=float, default=None, metavar="DEG",
                        help="shift the side sway earlier (+) or later (-) (overrides SWAY_PHASE)")
    parser.add_argument("--lift", type=float, default=None, metavar="DEG",
                        help="extra hip pitch while the foot swings forward (both legs)")
    parser.add_argument("--sway", type=float, default=None, metavar="DEG",
                        help="side-to-side hip_yaw sway in degrees, 0 = off (both legs)")
    args = parser.parse_args()

    # Options typed on the command line override the settings at the top of the file.
    for joint in LEAN:
        value = getattr(args, f"lean_{joint}")
        if value is not None:
            LEAN[joint] = value
    global DOUBLE_SUPPORT, STEP_TIME, SHORTEN, SWAY_PHASE   # we're changing the settings, not local copies
    if args.shorten is not None:
        SHORTEN = args.shorten
    if args.sway_phase is not None:
        SWAY_PHASE = args.sway_phase
    if args.double_support is not None:
        DOUBLE_SUPPORT = args.double_support
    if args.step_time is not None:
        STEP_TIME = args.step_time
    if args.gain is not None:
        BALANCE["pitch_gain"] = args.gain
    if args.damping is not None:
        BALANCE["pitch_damping"] = args.damping
    # --swing / --sway set the size; each leg keeps its own sign (direction) from the settings.
    for option, joints, field in ((args.swing, ("hip_pitch", "knee"), "swing"), (args.sway, ("hip_yaw",), "sway"),
                                  (args.lift, ("hip_pitch",), "lift")):
        if option is not None:
            for leg_joints in LEGS.values():
                for joint in joints:
                    cfg = leg_joints[joint]
                    cfg[field] = copysign(abs(option), cfg.get(field, 1) or 1)
    leg_names = ["left", "right"] if args.legs == "both" else [args.legs]
    if args.balance_test:
        args.balance = True                       # the balance test needs balance switched on

    # Share the robot's state with the eyes on the screen.
    face = StateFile()

    # Stop safely even if the SSH connection drops or the program is killed.
    signal.signal(signal.SIGTERM, _stop_on_signal)
    if hasattr(signal, "SIGHUP"):                 # SIGHUP doesn't exist on Windows
        signal.signal(signal.SIGHUP, _stop_on_signal)

    # Layer 0: settings typos. Caught before anything moves.
    try:
        check_config()
    except ValueError as e:
        face.write("fault", message=f"Config error: {e}")
        sys.exit(f"Config error: {e}")

    # Layer 1: the serial port. pyserial raises SerialException (an OSError) if it's wrong/busy.
    try:
        LX16A.initialize(leg.PORT)
    except OSError as e:
        face.write("fault", message=f"Could not open {leg.PORT}")
        sys.exit(f"Could not open {leg.PORT}: {e}\n(Run `ls /dev/cu.*` and check PORT in leg.py)")

    # Recording a pose for keyframe walking: read the limp servos, save, and stop here.
    if args.record:
        try:
            record_pose(args.record)
        except (ServoError, OSError) as e:
            sys.exit(f"Couldn't record the pose: {e}")
        return
    frames = None
    if args.keyframes or args.sequence:
        try:
            names = [n.strip() for n in (args.sequence or args.keyframes).split(",") if n.strip()]
            frames = load_sequence(names) if args.sequence else load_keyframes(names)
        except ValueError as e:
            sys.exit(f"Keyframes: {e}")

    # Layer 1b: the IMU. Opened BEFORE the servos power up, so the robot is still
    # while the gyro calibrates. Balancing needs it; plain walking can go on without it.
    sensor = None                                 # stays None if there's no IMU
    if args.simulate_imu or (USE_IMU and not args.no_imu):
        try:
            sensor = imu.open_imu(simulate=args.simulate_imu)
            print("IMU ready" + (" (simulated)" if args.simulate_imu else "")
                  + f": pitch {sensor.pitch:+.1f}, roll {sensor.roll:+.1f} deg.")
        except imu.IMUError as e:
            if args.balance:
                face.write("fault", message=f"IMU problem: {e}")
                sys.exit(f"IMU problem: {e}\nBalancing needs the IMU. Fix it, or run without --balance.")
            print(f"[warn] IMU not available ({e}). Walking without IMU data.")
    elif args.balance:
        sys.exit("--balance needs the IMU. Remove --no-imu, or set USE_IMU = True.")

    # Start the data file (only if there's an IMU to record from).
    log = None
    if sensor:
        try:
            log = DataLog()
            print(f"Recording IMU data to {os.path.relpath(log.path)}")
        except OSError as e:
            print(f"[warn] couldn't create the data log ({e}). Walking without recording.")

    # Layer 2: finding and configuring the servos. Close the IMU and data file first
    # if this fails, then exit with a message naming the problem.
    try:
        robot = Robot(leg_names)
    except (ServoError, OSError) as e:
        if log:
            log.close()
        if sensor:
            sensor.dev.close()
        face.write("fault", message=f"Setup failed: {e}")
        if isinstance(e, ServoTimeoutError):
            sys.exit(f"{joint_name(e.id_)} is not responding. Check its cable, power, and ID.")
        if isinstance(e, ServoError):
            sys.exit(f"Setup failed on {joint_name(e.id_)}: {type(e).__name__}: {e}")
        sys.exit(f"Lost connection to the servo bus during setup: {e}")

    # Layer 3: the walking loop. Whatever goes wrong inside 'try', the matching 'except'
    # prints why, and 'finally' ALWAYS runs the safe shutdown afterwards.
    end_mode, end_message = "stopped", ""        # what the eyes show after the loop ends
    try:
        face.write("starting")
        if frames:                                # start from the first recorded pose (stand)
            for name, (servo, cfg, offset, _) in robot.joints.items():
                side, joint = name.split()
                robot.joints[name] = (servo, cfg, offset, cfg["neutral"] + keyframe_angle(frames, side, joint, 0.0))
        robot.go_neutral()
        if sensor:
            # Calibration phase, always: holding still in the starting pose, recalibrate the gyro
            # and check the IMU is sane (e.g. not shifted in its mount) before anything moves.
            time.sleep(1.0)
            ok, msg, _, _ = imu.calibration_phase(sensor)
            print(msg)
            if not ok:
                raise RobotFault(msg)
        if sensor and args.balance:
            # Balance target = the tilt it actually has in the starting pose, measured now that
            # the pose is held (what made the kneeling shuffle stable, 2026-12-14).
            vals = []
            t1 = time.monotonic()
            while time.monotonic() - t1 < 0.5:
                vals.append(sensor.update()[0]); time.sleep(0.02)
            BALANCE["target_pitch"] = sum(vals) / len(vals)
            print(f"Balance target: pitch {BALANCE['target_pitch']:+.1f} (measured in the starting pose), "
                  f"gain {BALANCE['pitch_gain']:g}, damping {BALANCE['pitch_damping']:g}")
        # Print a summary line of the settings for this run.
        leaning = ", ".join(f"{j} {v:+g}" for j, v in LEAN.items() if v)
        mode = ("Balance test (standing still)" if args.balance_test
                else "Standing still" if args.stand
                else f"Pose sequence ({args.sequence})" if args.sequence
                else f"Keyframe walking ({args.keyframes})" if frames else "Walking")
        if args.backward and not (args.balance_test or args.stand):
            mode += " BACKWARD"
        print(f"{mode} with: {', '.join(leg_names)} leg(s)"
              + (f", lean: {leaning}" if leaning else "")
              + ("" if args.balance_test or args.stand else
                 f", step time: {STEP_TIME:g} s, swing: {abs(LEGS['left']['hip_pitch']['swing']):g}, "
                 f"sway: {abs(LEGS['left']['hip_yaw'].get('sway', 0)):g} (phase {SWAY_PHASE:+g}), shorten: {SHORTEN:g}, "
                 f"double support: {DOUBLE_SUPPORT:g}")
              + (", balance ON" if args.balance else "")
              + ". Press Control+C to stop.")
        if args.balance_test:
            print("Tilt the body gently BACK: it should crouch deeper. Tilt it forward: it should straighten.")
        start, cycle = time.monotonic(), 0
        while args.seconds is None or time.monotonic() - start < args.seconds:
            t = time.monotonic() - start          # seconds since walking started
            phase = (2 * pi * t / STEP_TIME) % (2 * pi)     # based on the clock, so speed stays steady
            if args.backward:
                phase = (-phase) % (2 * pi)       # same poses in reverse order: it steps backwards
            # How much of the full stride to use: 0 in the balance test (stand still),
            # otherwise rising from 0 to 1 over the first RAMP_STEPS steps (smooth start).
            amount = 0.0 if args.balance_test or args.stand else min(1.0, t / (RAMP_STEPS * STEP_TIME))

            # --- IMU: read the tilt, check for a fall, work out balance, record data ---
            corrections, knee_corr, hip_corr = {}, 0.0, 0.0
            if sensor:
                try:
                    pitch, roll = sensor.update()
                except imu.IMUError as e:
                    if args.balance:
                        # Balancing without a working IMU isn't safe: stop.
                        raise RobotFault(f"IMU stopped working: {e}")
                    # Not balancing: we only lose the data, so carry on walking.
                    print(f"[warn] IMU stopped working ({e}). Walking on without IMU data.")
                    sensor = None
                else:                             # runs only if the reading succeeded
                    if abs(pitch) > FALL_ANGLE or abs(roll) > FALL_ANGLE:
                        raise RobotFault(f"body tilted too far (pitch {pitch:+.0f}, roll {roll:+.0f} deg, "
                                         f"limit {FALL_ANGLE}). Stopped to avoid a fall.")
                    if args.balance:
                        corrections, knee_corr, hip_corr = balance_corrections(sensor, robot.joints)
                    if log:
                        log.write(t, phase, amount, sensor, knee_corr, hip_corr)
                    if args.balance_test and cycle % 10 == 0:
                        # Twice a second, show the tilt and the correction on one updating line.
                        print(f"\r  pitch {sensor.pitch:+6.1f}  roll {sensor.roll:+6.1f}  ->  "
                              f"crouch correction {knee_corr:+5.1f}  hip yaw correction {hip_corr:+5.1f}   ",
                              end="", flush=True)

            # --- Tell the eyes what's happening (at most 5 times a second) ---
            face.write("balance_test" if args.balance_test else "walking",
                       sensor.pitch if sensor else None, sensor.roll if sensor else None)

            # --- Move the legs to this loop's point in the step ---
            robot.pose(phase, amount, STEP_DT * 1000, corrections, frames)
            if cycle % HEALTH_EVERY == 0:
                robot.check_health()              # ~once a second: temperature, voltage, unplugged servo
            time.sleep(STEP_DT)
            cycle += 1
        print("Time's up.")
    except KeyboardInterrupt:
        print("\nStopped by user (Control+C).")
    except RobotFault as e:
        print(f"[FAULT] {e}")
        end_mode, end_message = "fault", str(e)
    except ServoArgumentError as e:
        print(f"[BUG] invalid value sent to {joint_name(e.id_)}: {e}")  # clamping should prevent this
        end_mode, end_message = "fault", str(e)
    except ServoError as e:
        print(f"[SERVO ERROR] {joint_name(e.id_)}: {type(e).__name__}: {e}")
        end_mode, end_message = "fault", str(e)
    except OSError as e:
        # pyserial errors are NOT ServoErrors: USB unplugged, write timeout, etc.
        print(f"[SERIAL ERROR] lost connection to the servo bus: {e}")
        end_mode, end_message = "fault", str(e)
    finally:
        robot.shutdown()
        face.write(end_mode, message=end_message)
        if log:
            log.close()
            print(f"IMU data saved: {os.path.relpath(log.path)} ({log.rows} rows)")
        if sensor:
            sensor.dev.close()


# Only run main() when this file is started directly (python walk.py), not when
# another file imports it.
if __name__ == "__main__":
    main()
