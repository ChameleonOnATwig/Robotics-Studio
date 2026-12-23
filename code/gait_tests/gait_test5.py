# Gait test 5, 20 s: hip +8 / knee -38, 3 s cycle, swing +-5 (trim L 0.9 / R 1.1), rock +-4 (soles flatter),
# bigger lift hip +5 / knee -10 (~8 mm). Stop + hold past 12 deg.
import serial, time, math, walk, imu
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.02)
def pkt(i, cmd, params=b''):
    body = bytes([i, len(params) + 3, cmd]) + params; return b'\x55\x55' + body + bytes([~sum(body) & 0xFF])
def send(i, cmd, params=b''): s.write(pkt(i, cmd, params)); s.flush(); time.sleep(0.004)
HIP0, CALF, SW, ROCK, LH, LK, T, SECS = 8.0, -30.0, 5.0, 4.0, 5.0, -10.0, 3.0, 20.0
TRIM = {"left": 0.9, "right": 1.1}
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
def command(a, ms):
    for side, js in walk.LEGS.items():
        for j, c in js.items():
            send(c['id'], 1, round((c['neutral'] + a[side][j]) / 0.24).to_bytes(2, 'little') + ms.to_bytes(2, 'little'))
sen = imu.open_imu(); time.sleep(0.2)
command(angles(0, 0.0), 1500); t0 = time.time()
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
command(angles(0, 0.0), 1000); time.sleep(1.2)
for k in range(0, len(rows), max(1, len(rows) // 8)):
    t, p, r = rows[k]; print(f"  t {t:4.1f}  pitch {p:+5.1f}  roll {r:+5.1f}")
print(f"pitch {min(x[1] for x in rows):+.1f}..{max(x[1] for x in rows):+.1f}, roll {min(x[2] for x in rows):+.1f}..{max(x[2] for x in rows):+.1f}")
print(f"STOPPED at {stop[0]:.1f} s: pitch {stop[1]:+.1f}, roll {stop[2]:+.1f}" if stop else f"finished {SECS:.0f} s")
print("HOLDING hip +8 / knee -38")
