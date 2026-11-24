#!/usr/bin/env python3
"""Check both IMUs through the Nucleo: prints acceleration in g for each, every 0.2 s.

    python3 imu_check.py --seconds 20

Use it for the tilt test: hold the robot (or the loose IMU board) flat for 5 s, then nose down,
then left side down. The axis that reads about +1 g or -1 g in each position tells you how the
board's axes map to the robot's forward, left and up. Needs pyserial (python3-serial).
"""
import argparse, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='/dev/ttyACM0')
ap.add_argument('--baud', type=int, default=230400)
ap.add_argument('--seconds', type=float, default=20)
a = ap.parse_args()
s = serial.Serial(a.port, a.baud, timeout=0.5)
time.sleep(0.3); s.reset_input_buffer()
t0, n = time.time(), 0
while time.time() - t0 < a.seconds:
    f = s.readline().decode('ascii', 'replace').strip().split(',')
    if f[0] != 'T' or len(f) != 21:
        continue
    n += 1
    if n % 20:
        continue
    flags = int(f[8])
    def g(i): return '  '.join(f'{c} {int(v) / 8192:+.2f}' for c, v in zip('xyz', f[i:i + 3]))
    imu1 = g(9) if not flags & 4 else 'read failed'
    imu2 = g(15) if not flags & 8 else 'read failed'
    print(f'chassis IMU: {imu1:<28} | payload IMU: {imu2}')
