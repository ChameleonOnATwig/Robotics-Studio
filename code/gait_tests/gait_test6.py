# Gait test 6, 20 s: as test 5 but trim L 0.95 / R 1.05. The Pi rebooted: first check the joints are
# near the stance (within 20 deg) so nothing jumps on the floor.
import serial, time, math, walk, imu
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.02)
def pkt(i, cmd, params=b''):
    body = bytes([i, len(params) + 3, cmd]) + params; return b'\x55\x55' + body + bytes([~sum(body) & 0xFF])
def send(i, cmd, params=b''): s.write(pkt(i, cmd, params)); s.flush(); time.sleep(0.004)
def ask(i, cmd, n):
    s.reset_input_buffer(); s.write(pkt(i, cmd)); s.flush(); buf = b''; end = time.time() + 0.06
    while time.time() < end:
        buf += s.read(16); k = buf.find(b'\x55\x55')
        while k >= 0 and len(buf) >= k + 6:
            L = buf[k + 3]; f = buf[k:k + 3 + L]
            if len(f) == 3 + L and f[2] == i and f[4] == cmd and f[-1] == ~sum(f[2:-1]) & 0xFF: return f[5:5 + n]
            k = buf.find(b'\x55\x55', k + 1)
    return None
HIP0, CALF, SW, ROCK, LH, LK, T, SECS = 8.0, -30.0, 5.0, 4.0, 5.0, -10.0, 3.0, 20.0
TRIM = {"left": 0.95, "right": 1.05}
def angles(t, k):
    p = 2 * math.pi * t / T
    out = {}
    for side, ph in (("left", 0.0), ("right", math.pi)):
        q = p + ph
        unload = max(0.0, math.cos(q))
        sw = SW * TRIM[side]
        out[side] = {"hip_yaw": k * ROCK * math.cos(p),
                     "hip_pitch": HIP0 + k * (sw * math.sin(q) + LH * unload),
                     "knee": (CALF - HIP0) + k * (-sw * math.sin(q) + LK * unload)}
    return out
stance = angles(0, 0.0)
far = []
for side, js in walk.LEGS.items():
    for j, c in js.items():
        p = ask(c['id'], 28, 2)
        if p is None: far.append(f"{side} {j}: no answer"); continue
        a = int.from_bytes(p, 'little', signed=True) * 0.24 - c['neutral']
        if abs(a - stance[side][j]) > 20: far.append(f"{side} {j} at {a:+.0f} (stance {stance[side][j]:+.0f})")
if far: raise SystemExit("STOP (nothing moved): " + "; ".join(far) + " -> lift it and say lift, or stand it by hand")
def command(a, ms):
    for side, js in walk.LEGS.items():
        for j, c in js.items():
            send(c['id'], 20, (0).to_bytes(2, 'little') + (1000).to_bytes(2, 'little')) if ms > 1000 else None
            send(c['id'], 1, round((c['neutral'] + a[side][j]) / 0.24).to_bytes(2, 'little') + ms.to_bytes(2, 'little'))
sen = imu.open_imu(); time.sleep(0.2)
command(stance, 1500); t0 = time.time()
while time.time() < t0 + 2.0: sen.update(); time.sleep(0.02)
p0 = sum(sen.update()[0] for _ in range(20)) / 20; r0 = sen.roll
print(f"start: pitch {p0:+.1f}, roll {r0:+.1f}")
t0, stop, rows = time.time(), None, []
while (t := time.time() - t0) < SECS:
    command(angles(t, min(1.0, t / T)), 60)
    p, r = sen.update(); rows.append((t, p, r))
    if abs(p - p0) > 12 or abs(r - r0) > 12:
        stop = (t, p, r); break
    time.sleep(0.03)
command(stance, 1000); time.sleep(1.2)
print(f"pitch {min(x[1] for x in rows):+.1f}..{max(x[1] for x in rows):+.1f}, roll {min(x[2] for x in rows):+.1f}..{max(x[2] for x in rows):+.1f}")
print(f"STOPPED at {stop[0]:.1f} s: pitch {stop[1]:+.1f}, roll {stop[2]:+.1f}" if stop else f"finished {SECS:.0f} s")
print("HOLDING hip +8 / knee -38")
