"""Kneeling shuffle (2026-12-14). Runs on the Pi, piped over ssh from the Mac:
    ssh ketkiketkar@<pi> 'cd ~/Robotics-Studio/code && ~/robot-venv/bin/python - CYCLE SWING SWAY SECONDS [GAIN] [DAMPING] [TRIM] [MAX_CORRECTION] [KNEEL_HIP] [RAMP_CYCLES] [KNEE_SWING]' < kneel_shuffle.py
TRIM steers: +0.1 makes the left leg's steps 10% bigger and the right leg's 10% smaller.
GAIN > 0 turns on IMU balance: both hip pitches tilt the body back toward the tilt it had at
the start (thighs are fixed while kneeling, so the hip pitch sets the body's tilt).
Pose the robot kneeling by hand (servos limp) first. It starts from exactly that pose:
knees are held where they are (if inside the servo's sensor range), the hip pitches swing
alternately and the hip yaws rock together. Sway sign sets the direction (+ went backward).
Every setting is checked before anything moves; on any failed check all servos go limp.
At the end the hips return to the start pose, everything goes limp and walk.py's limits
are restored.
"""
import serial, sys, time, walk, imu
from math import sin, cos, pi

T, SWd, SYd, DUR = (float(a) for a in sys.argv[1:5])
GAIN = float(sys.argv[5]) if len(sys.argv) > 5 else 0.0
DAMP = float(sys.argv[6]) if len(sys.argv) > 6 else 0.03
TRIM = float(sys.argv[7]) if len(sys.argv) > 7 else 0.0   # steering: + makes the LEFT leg's steps bigger
MAXC = float(sys.argv[8]) if len(sys.argv) > 8 else 10.0  # largest hip correction from the balance (deg)
KNEEL_HIP = float(sys.argv[9]) if len(sys.argv) > 9 else -3.0   # hip pitch in the kneeling pose (more + = body leans forward)
RAMP = float(sys.argv[10]) if len(sys.argv) > 10 else 1.0       # step cycles to grow from no motion to full size
KNEE_SW = float(sys.argv[11]) if len(sys.argv) > 11 else 0.0    # knee swing with its own thigh (deg; sign = direction)
FALL = 25.0     # deg per deg/s, max hip correction (deg), fall stop past target (deg)
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.02)


def pkt(i, cmd, params=b''):
    body = bytes([i, len(params) + 3, cmd]) + params
    return b'\x55\x55' + body + bytes([~sum(body) & 0xFF])


def send(i, cmd, params=b''):
    s.write(pkt(i, cmd, params)); s.flush(); time.sleep(0.01)


def ask(i, cmd, n):
    s.reset_input_buffer(); s.write(pkt(i, cmd)); s.flush(); buf = b''; end = time.time() + 0.06
    while time.time() < end:
        buf += s.read(16); k = buf.find(b'\x55\x55')
        while k >= 0 and len(buf) >= k + 6:
            L = buf[k + 3]; f = buf[k:k + 3 + L]
            if len(f) == 3 + L and f[2] == i and f[4] == cmd and f[-1] == ~sum(f[2:-1]) & 0xFF:
                return f[5:5 + n]
            k = buf.find(b'\x55\x55', k + 1)
    return None


def pos(i):
    r = [int.from_bytes(p, 'little', signed=True) for p in (ask(i, 28, 2) for _ in range(3)) if p]
    return round(sum(r) / len(r)) if r else None


def limits(i):
    l = ask(i, 21, 4)
    return (int.from_bytes(l[0:2], 'little'), int.from_bytes(l[2:4], 'little')) if l else None


def limp_all():
    for i in ids.values():
        send(i, 31, b'\x00')


ids = {f'{side} {j}': c['id'] for side, js in walk.LEGS.items() for j, c in js.items()}
hips = ['left hip_pitch', 'right hip_pitch', 'left hip_yaw', 'right hip_yaw']
SW, SY = round(SWd / 0.24), round(SYd / 0.24)
sensor = None
try:
    if GAIN > 0:                        # IMU first, while the robot is still limp and still
        sensor = imu.open_imu()         # the target tilt is measured later, once the kneeling pose is locked
    start = {n: pos(i) for n, i in ids.items()}
    for n, p in start.items():
        c = walk.LEGS[n.split()[0]][n.split()[1]]
        print(f'  {n:16s}: raw {p} ({p * 0.24 - c["neutral"]:+.1f} from zero)' if p is not None else f'  {n}: no reply')
    for n in hips:
        m = abs(SW) + 40 + (round(MAXC / 0.24) if 'pitch' in n and GAIN > 0 else 0)   # room for swing + correction
        if start[n] is None or not m <= start[n] <= 1000 - m:
            raise SystemExit(f'STOP (nothing moved): {n} at {start[n]} is too close to its servo edge')
    knees_held = [n for n in ('left knee', 'right knee') if start[n] is not None and 40 <= start[n] <= 960]
    print('knees to hold:', knees_held or 'none (both outside the sensor range, left limp)')

    # 1. widen the servo's own limits and CHECK that it took
    for i in ids.values():
        send(i, 29, bytes([0, 0, 0, 0]))                                    # position mode
        send(i, 20, (0).to_bytes(2, 'little') + (1000).to_bytes(2, 'little'))
    bad = {n: limits(i) for n, i in ids.items() if limits(i) != (0, 1000)}
    if bad:
        raise SystemExit(f'STOP: limits did not widen on {bad}')

    # 2. move to the proven kneeling pose (same on both legs, so it shuffles straighter),
    #    lock knees and hips there, then CHECK torque and position
    # The kneeling pose that worked (2026-12-14): degrees from each joint's zero, both legs.
    KNEEL = {'hip_pitch': KNEEL_HIP, 'knee': -97.0, 'hip_yaw': 0.0}
    if len(knees_held) == 2:
        for j, deg in KNEEL.items():
            for side in ('left', 'right'):
                n = f'{side} {j}'
                new = round((walk.LEGS[side][j]['neutral'] + deg) / 0.24)
                if abs(new - start[n]) > round(20 / 0.24):
                    raise SystemExit(f'STOP (nothing moved): {n} is {(start[n] - new) * 0.24:+.0f} deg from the kneeling '
                                     'pose; put it roughly in the kneeling pose by hand first')
                print(f'  {n}: {start[n]} -> {new} ({deg:+.0f} deg from zero)')
                start[n] = new
    for n in knees_held + hips:
        send(ids[n], 1, start[n].to_bytes(2, 'little') + (800).to_bytes(2, 'little'))
    time.sleep(1.1)
    for n in knees_held + hips:
        tq, p = ask(ids[n], 32, 1), pos(ids[n])
        if tq != b'\x01' or p is None or abs(p - start[n]) > 25:
            raise SystemExit(f'STOP: {n} not holding (torque {tq}, at {p}, should be {start[n]})')
    print('checks passed: limits wide, ' + ', '.join(knees_held + hips) + ' holding')
    if sensor:                          # calibration phase, holding still in the locked kneeling pose
        time.sleep(1.0)
        ok, msg, target, _ = imu.calibration_phase(sensor)
        print(msg)
        if not ok:
            raise SystemExit('STOP (nothing moved after the calibration): ' + msg)
        print(f'IMU balance ON: target pitch {target:+.1f} (measured in the kneeling pose), gain {GAIN:g}, '
              f'damping {DAMP:g}, max {MAXC:g} deg')

    # 3. shuffle
    t0 = time.time(); log = []; imu_bad = 0
    while (t := time.time() - t0) < DUR:
        ramp = min(1.0, t / (RAMP * T)); p = 2 * pi * t / T
        corr = 0.0
        if sensor:
            try:
                pitch, _ = sensor.update()
                imu_bad = 0
            except imu.IMUError as e:            # a loose IMU wire gives brief bad readings:
                imu_bad += 1                     # ride through them without balance correction
                if imu_bad * 0.03 > 0.5:
                    raise SystemExit(f'STOP: the IMU stopped working for over 0.5 s ({e}); check its wires')
                pitch = None
        if sensor and pitch is not None:
            if abs(pitch - target) > FALL:
                trail = ', '.join(f'{x[1]:+.0f}' for x in log[-15::3])
                raise SystemExit(f'FALL STOP at {t:.1f} s: pitch {pitch:+.1f}, {pitch - target:+.1f} past the target '
                                 f'(pitch just before: {trail})')
            # Measured 2026-12-15: when kneeling, a MORE NEGATIVE hip pitch tilts the body BACK
            # (hip -3 -> body -7, hip -8 -> body -10.6). So tipping back (pitch below target) needs
            # a POSITIVE hip correction. (Before this fix the correction pushed the wrong way.)
            corr = max(-MAXC, min(MAXC, GAIN * (target - pitch) - DAMP * sensor.pitch_rate))
            log.append((t, pitch, corr))
        c = round(corr / 0.24)
        tgt = {'left hip_pitch': start['left hip_pitch'] + ramp * SW * (1 + TRIM) * sin(p) + c,
               'right hip_pitch': start['right hip_pitch'] - ramp * SW * (1 - TRIM) * sin(p) + c,
               'left knee': start['left knee'] + ramp * KNEE_SW * sin(p),
               'right knee': start['right knee'] - ramp * KNEE_SW * sin(p),
               'left hip_yaw': start['left hip_yaw'] + ramp * SY * cos(p),
               'right hip_yaw': start['right hip_yaw'] + ramp * SY * cos(p)}
        for n, v in tgt.items():
            s.write(pkt(ids[n], 1, round(v).to_bytes(2, 'little') + (40).to_bytes(2, 'little')))
        s.flush()
        time.sleep(0.03)
    knee_end = {n: (pos(ids[n]), ask(ids[n], 32, 1) == b'\x01') for n in knees_held}
    for n in hips:
        send(ids[n], 1, start[n].to_bytes(2, 'little') + (800).to_bytes(2, 'little'))
    time.sleep(1.0)
    if log:
        ps = [x[1] for x in log]; cs = [x[2] for x in log]
        print(f'IMU: pitch {min(ps):+.1f}..{max(ps):+.1f} (target {target:+.1f}), hip correction {min(cs):+.1f}..{max(cs):+.1f}')
        for x in log[::max(1, len(log) // 12)]:
            print(f'   t {x[0]:5.1f}  pitch {x[1]:+6.1f}  correction {x[2]:+5.1f}')
    print(f'finished {DUR:g} s shuffle (cycle {T:g} s, swing {SWd:g}, sway {SYd:g}, gain {GAIN:g}, trim {TRIM:+g}); knees at the end '
          + ', '.join(f'{n} raw {p} torque {"ON" if on else "off"} (started {start[n]})' for n, (p, on) in knee_end.items()))
finally:
    limp_all()
    if sensor:
        sensor.dev.close()
    for side, js in walk.LEGS.items():
        for c in js.values():
            lo, hi = (round(x / 0.24) for x in c['limits'])
            send(c['id'], 20, lo.to_bytes(2, 'little') + hi.to_bytes(2, 'little'))
    print('all limp, walk.py limits restored')
