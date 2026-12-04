#!/usr/bin/env python3
"""Manual drive from the browser dashboard: hold the arrow keys (or WASD) to drive.

The dashboard (robot_control_server.py) writes the keys you are holding to /tmp/amr_drive.json about 10 times
a second. This script reads that file, turns it into P (PWM) commands for the Nucleo and logs everything with
LiveLog, so the vibration graph and LiDAR view work while you drive.

Safety
- Motion only while a key is held: if the newest key state is older than 0.35 s (key released, browser closed,
  Wi-Fi dropped) the command goes to zero and S is sent. The Nucleo also stops by itself 0.5 s after commands stop.
- Speed is ramped (no jumps) and capped by --max-pwm.
- With the LiDAR on, forward motion is blocked when something is closer than --guard-m in the front +-30 deg.
  This only points the right way after the LiDAR direction check (lidar_wander.py --calibrate).
- First run with the wheels OFF the ground. Motor switch within reach.

Run by hand (no dashboard): it just waits with the motors stopped, since nothing writes the key file.
"""
import argparse, json, os, sys, threading, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_log import LiveLog, LidarThread, parse_t  # noqa: E402

DRIVE = '/tmp/amr_drive.json'
STALE_S = 0.35


def read_keys():
    """-> (forward -1..1, turn -1..1 (+ = left), speed 0.2..1) or zeros if stale/missing."""
    try:
        if time.time() - os.stat(DRIVE).st_mtime > STALE_S:
            return 0.0, 0.0, 0.0
        with open(DRIVE) as fh:
            d = json.load(fh)
        if time.time() - float(d.get('t', 0)) > STALE_S:
            return 0.0, 0.0, 0.0
        clip = lambda v, lo, hi: max(lo, min(hi, float(v)))
        return clip(d.get('x', 0), -1, 1), clip(d.get('z', 0), -1, 1), clip(d.get('s', 0.5), 0.2, 1.0)
    except (OSError, ValueError, TypeError):
        return 0.0, 0.0, 0.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--nucleo-port', default='/dev/ttyACM0'); ap.add_argument('--lidar-port', default='/dev/ttyUSB0')
    ap.add_argument('--max-pwm', type=int, default=300, help='PWM (of 1000) at full speed slider, straight; up to 1000')
    ap.add_argument('--turn-ratio', type=float, default=1.2, help='turn PWM = max-pwm x this (spinning needs more)')
    ap.add_argument('--ramp', type=float, default=1500, help='max PWM change per second')
    ap.add_argument('--seconds', type=float, default=300)
    ap.add_argument('--no-lidar', action='store_true'); ap.add_argument('--guard-m', type=float, default=0.20)
    ap.add_argument('--lidar-offset', type=float, default=0.0); ap.add_argument('--lidar-ccw', action='store_true')
    ap.add_argument('--invert-left', action='store_true'); ap.add_argument('--invert-right', action='store_true')
    ap.add_argument('--balance', type=float, default=0.0,
                    help='straight-line trim in %%: 0 = none; +10 = left motor slowed 10%% (use if it drifts right); '
                         '-10 = right motor slowed 10%% (use if it drifts left). Range -50..50')
    a = ap.parse_args()
    if not 0 < a.max_pwm <= 1000:
        sys.exit('--max-pwm must be 1..1000')
    if not -50 <= a.balance <= 50:
        sys.exit('--balance must be -50..50 (percent; 0 = no trim)')

    import serial
    log = LiveLog('manual')
    print(f'Logging to {log.dir}')
    ser = serial.Serial(a.nucleo_port, 230400, timeout=0.05)
    time.sleep(0.3); ser.reset_input_buffer()
    wlock, stop_reader = threading.Lock(), threading.Event()

    def send(cmd):
        with wlock:
            ser.write((cmd + '\n').encode())

    def read_telemetry():
        while not stop_reader.is_set():
            try:
                d = parse_t(ser.readline().decode('ascii', 'replace'))
            except Exception:
                break
            if d:
                log.nucleo(d)
    threading.Thread(target=read_telemetry, daemon=True).start()
    lid = None if a.no_lidar else LidarThread(log, a.lidar_port, a.lidar_offset, a.lidar_ccw).start()

    send('S')
    limit = min(1000, int(round(a.max_pwm * max(1.0, a.turn_ratio))))
    send(f'L,{limit}')                                     # firmware PWM cap (resets to 600 at Nucleo boot)
    print(f'MANUAL DRIVE ready: hold the arrow keys in the dashboard. Max PWM {a.max_pwm}. '
          f'Esc or STOP to end. {"LiDAR guard " + str(a.guard_m) + " m" if lid else "no LiDAR"}')
    log.event('manual drive ready')
    cur_l = cur_r = 0.0
    moving, blocked, last_print, dt = False, False, 0.0, 0.05
    t_start = time.monotonic()
    try:
        while time.monotonic() - t_start < a.seconds:
            x, z, s = read_keys()
            # LiDAR guard: no forward motion towards something close (fresh scan only)
            was_blocked, blocked = blocked, False
            if lid and x > 0 and a.guard_m > 0:
                pts, ts = lid.latest()
                if time.monotonic() - ts < 1.0 and pts:
                    front = min((r for ang, r in pts if abs(ang) <= 30), default=9.9)
                    if front < a.guard_m:
                        x, blocked = 0.0, True
            if blocked and not was_blocked:
                msg = f'forward blocked: obstacle within {a.guard_m:.2f} m'; print(msg); log.event(msg)
            fwd = x * a.max_pwm * s
            trn = z * a.max_pwm * a.turn_ratio * s
            tgt_l, tgt_r = fwd - trn, fwd + trn                   # + turn = left: left wheel back, right forward
            m = max(abs(tgt_l), abs(tgt_r), 1.0)
            cap = a.max_pwm * max(1.0, a.turn_ratio)
            if m > cap:
                tgt_l, tgt_r = tgt_l * cap / m, tgt_r * cap / m
            step = a.ramp * dt
            if tgt_l == 0 and tgt_r == 0 and (abs(cur_l) <= step and abs(cur_r) <= step):
                cur_l = cur_r = 0.0
            else:
                cur_l += max(-step, min(step, tgt_l - cur_l))
                cur_r += max(-step, min(step, tgt_r - cur_r))
            if cur_l == 0 and cur_r == 0:
                if moving:
                    send('S'); moving = False; log.event('stopped (no key held)')
            else:
                l = -cur_l if a.invert_left else cur_l
                r = -cur_r if a.invert_right else cur_r
                if a.balance > 0:   l *= 1 - a.balance / 100       # slow the stronger left motor
                elif a.balance < 0: r *= 1 + a.balance / 100       # slow the stronger right motor
                send(f'P,{int(round(l))},{int(round(r))}'); moving = True
            state = 'BLOCKED' if blocked else ('DRIVE' if moving else 'IDLE')
            log.set(mode='manual', state=state, cmd=[int(cur_l), int(cur_r)], speed_pct=int(s * 100))
            now = time.monotonic()
            if now - last_print > 1.0:
                print(f'{now - t_start:5.1f} s  {state:7s}  PWM L {int(cur_l):+4d}  R {int(cur_r):+4d}')
                last_print = now
            time.sleep(dt)                                       # 20 Hz loop; Nucleo times out after 0.5 s
        print('time limit reached')
    except KeyboardInterrupt:
        print('stopped')
    finally:
        send('S'); time.sleep(0.1); send('S'); send('L,600')   # back to the firmware default cap
        stop_reader.set(); time.sleep(0.1)
        if lid:
            lid.stop()
        ser.close(); log.close()
        try:
            os.remove(DRIVE)
        except OSError:
            pass


if __name__ == '__main__':
    main()
