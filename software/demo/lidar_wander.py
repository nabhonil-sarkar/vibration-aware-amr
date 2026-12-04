#!/usr/bin/env python3
"""LiDAR wander demo (for a video): drive straight, stop when something is within 30 cm ahead,
turn on the spot towards the most open direction, carry on.

Runs on the Raspberry Pi 5 with the RPLIDAR A1 on /dev/ttyUSB0 and the NUCLEO-F401RE (firmware v0.2) on /dev/ttyACM0.
It drives the motors open loop with the firmware's P (PWM) command, so it does not need the counts per wheel turn.
NOT a safety-rated controller: low speed, motor switch within reach, clear area, someone watching.

Steps (do them in this order):
  1. Direction check, no driving. Put a box in front of the robot, then on its LEFT:
         python3 lidar_wander.py --calibrate
     In front the box should read about 0 deg, on the left about +90 deg. If front is not ~0, pass
     --lidar-offset <the angle shown in front>. If left reads about -90, add --lidar-ccw.
  2. Dry run, wheels OFF the ground: prints what it would do, sends no motor commands.
         python3 lidar_wander.py --dry-run
  3. Wheels off the ground, motors on: both wheels should turn forward, then reverse one when you put a hand 25 cm ahead.
         python3 lidar_wander.py --seconds 20
  4. On the floor, clear area:
         python3 lidar_wander.py --seconds 60
Ctrl+C stops at any time (sends S). The Nucleo also stops the motors by itself 0.5 s after commands stop.
"""
import argparse, math, os, sys, threading, time

import serial
from rplidar import RPLidar

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_log import LiveLog, parse_t


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class LidarReader(threading.Thread):
    """Keeps the latest scan as a list of (robot_angle_deg, distance_m): 0 = forward, positive = left."""

    def __init__(self, port, offset, cw, min_m):
        super().__init__(daemon=True)
        self.port, self.offset, self.cw, self.min_m = port, offset, cw, min_m
        self.lock, self.scan, self.t, self.err, self.n = threading.Lock(), [], 0.0, None, 0
        self.stop_flag = threading.Event()
        self.log = None

    def run(self):
        lidar = None
        try:
            lidar = RPLidar(self.port, baudrate=115200)
            for scan in lidar.iter_scans(max_buf_meas=3000, min_len=5):
                if self.stop_flag.is_set():
                    break
                pts = []
                for q, ang, dist in scan:
                    d = dist / 1000.0
                    if q == 0 or d < self.min_m:            # ignore bad returns and the robot's own columns/cables
                        continue
                    a = ang - self.offset
                    pts.append((wrap(-a if self.cw else a), d))
                with self.lock:
                    self.scan, self.t, self.n = pts, time.monotonic(), self.n + 1
                if self.log is not None:
                    self.log.lidar(pts)
        except Exception as e:
            self.err = f'{type(e).__name__}: {e}'
        finally:
            if lidar is not None:
                try:
                    lidar.stop(); lidar.stop_motor(); lidar.disconnect()
                except Exception:
                    pass

    def latest(self):
        with self.lock:
            return list(self.scan), self.t


def sector_min(pts, centre, half):
    ds = [d for a, d in pts if abs(wrap(a - centre)) <= half]
    return min(ds) if ds else float('inf')


def best_heading(pts, half=20.0, step=15):
    """Direction (robot frame) with the most clearance; ties go to the smaller turn."""
    best, score = 0.0, -1e9
    for h in range(-180, 180, step):
        c = min(sector_min(pts, h, half), 4.0)
        s = c - 0.002 * abs(h)
        if s > score:
            best, score = float(h), s
    return best, sector_min(pts, best, half)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--lidar-port', default='/dev/ttyUSB0'); ap.add_argument('--nucleo-port', default='/dev/ttyACM0')
    ap.add_argument('--lidar-offset', type=float, default=0.0, help='LiDAR angle (deg) that points straight ahead')
    ap.add_argument('--lidar-ccw', action='store_true', help='set if LiDAR angles increase anticlockwise')
    ap.add_argument('--stop-m', type=float, default=0.30, help='stop if anything this close ahead')
    ap.add_argument('--clear-m', type=float, default=0.50, help='stop turning once the front is this clear')
    ap.add_argument('--front-deg', type=float, default=30.0, help='half-width of the front sector checked')
    ap.add_argument('--fwd-pwm', type=int, default=350); ap.add_argument('--turn-pwm', type=int, default=380)
    ap.add_argument('--invert-left', action='store_true'); ap.add_argument('--invert-right', action='store_true')
    ap.add_argument('--seconds', type=float, default=60.0); ap.add_argument('--min-range', type=float, default=0.15)
    ap.add_argument('--dry-run', action='store_true', help='decide and print, but send no motor commands')
    ap.add_argument('--calibrate', action='store_true', help='print where the nearest object is; no driving')
    a = ap.parse_args()

    lid = LidarReader(a.lidar_port, a.lidar_offset, not a.lidar_ccw, a.min_range)
    lid.start()
    t0 = time.monotonic()
    while not lid.latest()[0] and time.monotonic() - t0 < 8:
        if lid.err:
            raise SystemExit('LiDAR error: ' + lid.err)
        time.sleep(0.1)
    if not lid.latest()[0]:
        raise SystemExit('No LiDAR scans: check /dev/ttyUSB0 and that the LiDAR is spinning.')

    if a.calibrate:
        print('Direction check: no driving. Box in front should read ~0 deg, on the left ~+90 deg. Ctrl+C to stop.')
        try:
            while True:
                pts, _ = lid.latest()
                near = min(pts, key=lambda p: p[1])
                print(f'nearest object: {near[1]:.2f} m at {near[0]:+6.1f} deg   (front 0, left +90, right -90)')
                time.sleep(0.5)
        except KeyboardInterrupt:
            pass
        lid.stop_flag.set(); return

    log = LiveLog('wander_dry' if a.dry_run else 'wander')
    lid.log = log
    print(f'Logging to {log.dir}')
    ser = None if a.dry_run else serial.Serial(a.nucleo_port, 230400, timeout=0.05)
    reader_stop = threading.Event()
    if ser:
        time.sleep(0.3); ser.reset_input_buffer()

        def read_telemetry():
            while not reader_stop.is_set():
                try:
                    d = parse_t(ser.readline().decode('ascii', 'replace'))
                except Exception:
                    break
                if d:
                    log.nucleo(d)
        threading.Thread(target=read_telemetry, daemon=True).start()

    def drive(l, r):
        l = -l if a.invert_left else l
        r = -r if a.invert_right else r
        if ser:
            ser.write(f'P,{int(l)},{int(r)}\n'.encode())
        return l, r

    def stop():
        if ser:
            ser.write(b'S\n')

    state, turn_dir, turn_t0, last_print = 'FORWARD', 1, 0.0, 0.0
    print('DRY RUN: no motor commands.' if a.dry_run else 'DRIVING. Motor switch within reach. Ctrl+C to stop.')
    t_start = time.monotonic()
    try:
        while time.monotonic() - t_start < a.seconds:
            now = time.monotonic()
            pts, t_scan = lid.latest()
            if now - t_scan > 0.6 or not pts:                # stale LiDAR: stop and wait
                stop(); state = 'WAIT'
                time.sleep(0.1); continue
            front = sector_min(pts, 0.0, a.front_deg)
            if state in ('FORWARD', 'WAIT'):
                if front < a.stop_m:
                    h, clr = best_heading(pts)
                    turn_dir = 1 if h >= 0 else -1
                    state, turn_t0 = 'TURN', now
                    msg = f'obstacle {front:.2f} m ahead -> turning {"left" if turn_dir > 0 else "right"} towards {h:+.0f} deg ({clr:.2f} m free)'
                    print(msg); log.event(msg)
                else:
                    state = 'FORWARD'
                    cmd = drive(a.fwd_pwm, a.fwd_pwm)
            if state == 'TURN':
                if front > a.clear_m and now - turn_t0 > 0.3:
                    state = 'FORWARD'; print(f'clear ({front:.2f} m ahead) -> forward'); log.event(f'clear ({front:.2f} m ahead) -> forward')
                    cmd = drive(a.fwd_pwm, a.fwd_pwm)
                elif now - turn_t0 > 6.0:                    # stuck turning: try the other way
                    turn_dir, turn_t0 = -turn_dir, now
                    print('turned 6 s without clearing -> reversing turn direction')
                else:
                    cmd = drive(-a.turn_pwm * turn_dir, a.turn_pwm * turn_dir)
            if now - last_print > 1.0:
                print(f'{now - t_start:5.1f} s  {state:7s}  front {front:4.2f} m  scans {lid.n}')
                last_print = now
            log.set(mode='wander', state=state, front_m=round(front, 3) if front != float('inf') else None)
            time.sleep(0.1)                                  # 10 Hz commands (Nucleo times out after 0.5 s)
    except KeyboardInterrupt:
        print('stopped by Ctrl+C')
    finally:
        stop(); time.sleep(0.1); stop()
        reader_stop.set(); time.sleep(0.1)
        if ser:
            ser.close()
        lid.stop_flag.set(); time.sleep(0.5)
        log.close()
        print('Motors stopped.'); print(f'Saved: {log.dir}')


if __name__ == '__main__':
    main()
