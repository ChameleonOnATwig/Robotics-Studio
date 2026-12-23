# Make every leg servo go limp (torque off). Run any time to stop holding.
import serial, time, walk
s = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.02)
for side, js in walk.LEGS.items():
    for j, c in js.items():
        body = bytes([c['id'], 4, 31, 0]); s.write(b'\x55\x55' + body + bytes([~sum(body) & 0xFF])); s.flush(); time.sleep(0.01)
print("all servos limp")
