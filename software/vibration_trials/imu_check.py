#!/usr/bin/env python3
"""Check both IMUs through the Nucleo: prints acceleration in g for each, every 0.2 s.

    python3 imu_check.py --seconds 20

Use it for the tilt test: hold the robot (or the loose IMU board) flat for 5 s, then nose down,
then left side down. The axis that reads about +1 g or -1 g in each position tells you how the
board's axes map to the robot's forward, left and up. Needs pyserial (python3-serial).

It also feeds the browser dashboard (software/demo/live_log.py), so the IMU readouts and the vibration
trace update live, and it saves the readings to ~/amr_logs/<time>_imu_check/. Use --no-live to skip that.
"""
import argparse, os, sys, time
import serial

ap = argparse.ArgumentParser()
ap.add_argument('--port', default='/dev/ttyACM0')
ap.add_argument('--baud', type=int, default=230400)
ap.add_argument('--seconds', type=float, default=20)
ap.add_argument('--no-live', action='store_true', help='do not publish to the browser dashboard')
a = ap.parse_args()

live = parse_t = None
if not a.no_live:
    try:                                   # optional: the check works the same without it
        sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'demo'))
        from live_log import LiveLog, parse_t
        live = LiveLog('imu_check'); live.set(mode='imu_check', state='reading')
    except Exception as e:
        print('(dashboard live view off:', e, ')'); live = None

s = serial.Serial(a.port, a.baud, timeout=0.5)
time.sleep(0.3); s.reset_input_buffer()
t0, n = time.time(), 0
try:
    while time.time() - t0 < a.seconds:
        line = s.readline().decode('ascii', 'replace')
        f = line.strip().split(',')
        if f[0] != 'T' or len(f) != 21:
            continue
        if live is not None:
            try:
                d = parse_t(line)
                if d:
                    live.nucleo(d)
            except Exception as e:             # never let the dashboard break the check
                print('(dashboard live view stopped:', e, ')'); live = None
        n += 1
        if n % 20:
            continue
        flags = int(f[8])
        def g(i): return '  '.join(f'{c} {int(v) / 8192:+.2f}' for c, v in zip('xyz', f[i:i + 3]))
        imu1 = g(9) if not flags & 4 else 'read failed'
        imu2 = g(15) if not flags & 8 else 'read failed'
        print(f'chassis IMU: {imu1:<28} | payload IMU: {imu2}')
except KeyboardInterrupt:
    pass
finally:
    s.close()
    if live is not None:
        live.close()
