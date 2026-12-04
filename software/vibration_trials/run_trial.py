#!/usr/bin/env python3
"""One vibration trial run on the robot: drive straight, log both IMUs, stop.

Runs on the Raspberry Pi 5 with the NUCLEO-F401RE on USB (firmware v0.2). No ROS needed.

    # fixed speed (baseline): the controller's limits and checks, no adaptation
    python3 run_trial.py --mode fixed    --speed 0.10 --distance 2.0 --counts-per-rev 1234 --label fast_1
    # adaptive: the same, plus speed scaling from the payload IMU
    python3 run_trial.py --mode adaptive --speed 0.10 --distance 2.0 --counts-per-rev 1234 --label adapt_1
    # offline check with a simulated Nucleo (SIMULATED, not a robot result)
    python3 run_trial.py --simulate --mode adaptive --speed 0.10 --distance 2.0 --counts-per-rev 1000

How it works
- Every telemetry line from the Nucleo (100 Hz) is logged and its payload-IMU sample is fed to the
  vibration controller (software/vibration_aware_control/core.py). The Nucleo's own millisecond clock is
  the time base for everything, so batched serial reads cannot cause false timeouts.
- Every 5th line (20 Hz) the controller is stepped and the result is sent as a V (counts/s) or P (PWM)
  command. If telemetry stops, no commands are sent and the Nucleo's 0.5 s timeout stops the motors.
- The run ends when the mean encoder distance reaches --distance, or after --max-seconds, or on any
  fault (IMU read failure, controller fault, Ctrl+C). The script then sends S (stop).

Safety: first runs with the wheels OFF the ground, relay cut-off within reach, low speed. This is not a
safety-rated controller.
"""
import argparse
import csv
import json
import math
import os
import sys
import time
from datetime import datetime

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (os.path.join(HERE, '..', 'vibration_aware_control'), HERE):
    if os.path.isdir(os.path.join(p, 'vibration_aware_control')):
        sys.path.insert(0, p)
from vibration_aware_control.core import Config, Controller  # noqa: E402

try:                                   # optional: live view on the browser dashboard (software/demo/live_log.py)
    sys.path.insert(0, os.path.join(HERE, '..', 'demo'))
    import live_log
except Exception:                      # the trial runs the same without it
    live_log = None

G = 9.80665
ACC_LSB_PER_G = 8192.0          # firmware sets +-4 g
FIELDS = ['ms', 'encL', 'encR', 'spdL', 'spdR', 'pwmL', 'pwmR', 'flags',
          'ax1', 'ay1', 'az1', 'gx1', 'gy1', 'gz1', 'ax2', 'ay2', 'az2', 'gx2', 'gy2', 'gz2']
HARD_SPEED_CAP = 0.20           # m/s; the motors' calculated no-load top speed is about 0.14 m/s


def parse_t(line):
    p = line.strip().split(',')
    if len(p) != 21 or p[0] != 'T':
        return None
    try:
        return dict(zip(FIELDS, map(int, p[1:])))
    except ValueError:
        return None


class FakeNucleo:
    """SIMULATED Nucleo for offline checks: first-order wheel response, IMU noise and a bump strip.
    Not a model of the real robot."""
    def __init__(self, counts_per_m, bump_from_m=0.8, bump_to_m=1.2, seed=1):
        import random
        self.rng = random.Random(seed)
        self.cpm = counts_per_m
        self.ms = 0
        self.enc = 0.0
        self.spd = 0.0
        self.target = 0.0
        self.enabled = False
        self.last_cmd_ms = -10_000
        self.bump = (bump_from_m, bump_to_m)
        self.out = []

    def write(self, data):
        for line in data.decode().splitlines():
            if line.startswith('V,'):
                self.target = float(line.split(',')[1]); self.enabled = True; self.last_cmd_ms = self.ms
            elif line.startswith('P,'):
                self.target = float(line.split(',')[1]) * self.cpm * 0.15 / 600; self.enabled = True
                self.last_cmd_ms = self.ms
            elif line.strip() == 'S':
                self.target = 0.0; self.enabled = False
            elif line.strip() == 'Z':
                self.enc = 0.0
            elif line.strip() == 'I':
                self.out.append('I,fw=SIMULATED\n')

    def readline(self):
        if self.out:
            return self.out.pop(0).encode()
        self.ms += 10
        if self.ms - self.last_cmd_ms > 500:
            self.enabled = False
        tgt = self.target if self.enabled else 0.0
        self.spd += (tgt - self.spd) * 0.15
        self.enc += self.spd * 0.01
        x_m = self.enc / self.cpm
        v = self.spd / self.cpm
        on_bump = self.bump[0] <= x_m <= self.bump[1]
        amp = (4.0 if on_bump else 0.3) * (v / 0.1) ** 1.5 if v > 0 else 0.0
        t = self.ms / 1000

        def acc(scale):
            ax = scale * amp * 0.4 * math.sin(2 * math.pi * 7 * t) + self.rng.gauss(0, 0.02)
            ay = scale * amp * 0.3 * math.sin(2 * math.pi * 11 * t) + self.rng.gauss(0, 0.02)
            az = G + scale * amp * math.sin(2 * math.pi * 9 * t) + self.rng.gauss(0, 0.03)
            return [int(round(a / G * ACC_LSB_PER_G)) for a in (ax, ay, az)]
        a1, a2 = acc(1.0), acc(0.7)
        flags = (1 if self.enabled else 0) | (32 if self.enabled else 0)
        vals = [self.ms, int(self.enc), int(self.enc), int(self.spd), int(self.spd), 0, 0, flags,
                *a1, 0, 0, 0, *a2, 0, 0, 0]
        return ('T,' + ','.join(map(str, vals)) + '\n').encode()

    def reset_input_buffer(self):
        pass

    def close(self):
        pass


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['fixed', 'adaptive'], required=True)
    ap.add_argument('--speed', type=float, required=True, help='requested straight-line speed, m/s')
    ap.add_argument('--distance', type=float, default=2.0, help='stop after this distance, m')
    ap.add_argument('--counts-per-rev', type=float, required=True,
                    help='encoder counts per WHEEL turn (measure: mark the wheel, turn it 10 times)')
    ap.add_argument('--wheel-diameter', type=float, default=0.06632, help='m (measured 66.32 mm)')
    ap.add_argument('--drive', choices=['vel', 'pwm'], default='vel',
                    help='vel: V command in counts/s (Nucleo PI loop); pwm: open-loop P command')
    ap.add_argument('--pwm-at-speed', type=int, default=400,
                    help='with --drive pwm: PWM (of 1000) that gives --speed; scaled linearly')
    ap.add_argument('--payload-imu', type=int, choices=[1, 2], default=2, help='2 = deck IMU (0x69)')
    ap.add_argument('--max-seconds', type=float, default=40.0)
    ap.add_argument('--label', default='')
    ap.add_argument('--deck', default='rigid', help='rigid or isolated, for the log')
    ap.add_argument('--payload-kg', type=float, default=None, help='for the log')
    ap.add_argument('--notes', default='')
    ap.add_argument('--out', default='trial_runs')
    ap.add_argument('--port', default='/dev/ttyACM0')
    ap.add_argument('--baud', type=int, default=230400)
    ap.add_argument('--simulate', action='store_true', help='use a SIMULATED Nucleo (offline check)')
    ap.add_argument('--no-live', action='store_true', help='do not publish to the browser dashboard')
    ap.add_argument('--lidar', action='store_true', help='also record the LiDAR (read-only) for the dashboard view')
    ap.add_argument('--lidar-port', default='/dev/ttyUSB0')
    a = ap.parse_args()

    if not 0 < a.speed <= HARD_SPEED_CAP:
        sys.exit(f'--speed must be between 0 and {HARD_SPEED_CAP} m/s')
    counts_per_m = a.counts_per_rev / (math.pi * a.wheel_diameter)
    cfg = Config(adaptive=(a.mode == 'adaptive'), max_linear=max(a.speed, 0.05),
                 max_linear_accel=0.25, max_angular=0.6)
    ctl = Controller(cfg)

    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    name = f"{stamp}_{a.mode}_{a.speed:.3f}" + (f"_{a.label}" if a.label else '') + ('_SIM' if a.simulate else '')
    os.makedirs(a.out, exist_ok=True)
    csv_path = os.path.join(a.out, name + '.csv')
    meta_path = os.path.join(a.out, name + '.json')

    if a.simulate:
        ser = FakeNucleo(counts_per_m)
    else:
        import serial  # pyserial (python3-serial)
        ser = serial.Serial(a.port, a.baud, timeout=0.2)
        time.sleep(0.3)
        ser.reset_input_buffer()

    def send(cmd):
        ser.write((cmd + '\n').encode())

    meta = {'data_type': 'SIMULATED Nucleo, not a robot result' if a.simulate else 'robot run',
            'mode': a.mode, 'requested_speed_m_s': a.speed, 'distance_m': a.distance,
            'counts_per_rev': a.counts_per_rev, 'wheel_diameter_m': a.wheel_diameter,
            'counts_per_m': counts_per_m, 'drive': a.drive, 'payload_imu': a.payload_imu,
            'deck': a.deck, 'payload_kg': a.payload_kg, 'label': a.label, 'notes': a.notes,
            'controller_config': cfg.__dict__.copy(), 'started': stamp}
    live = lid = None
    if live_log is not None and not a.no_live and not a.simulate:
        try:
            live = live_log.LiveLog('trial_' + (a.label or a.mode))
            live.event(f'trial {name}'); live.set(mode='trial', state='warmup')
            if a.lidar:
                lid = live_log.LidarThread(live, a.lidar_port).start()
        except Exception as e:
            print('  (dashboard live view off:', e, ')'); live = None

    def to_live(d, st=None, dist=None):
        nonlocal live
        if live is None:
            return
        try:
            live.nucleo(d)
            if st is not None:
                live.set(state=st['state'], phase=phase, dist_m=round(dist, 3), cmd_m_s=round(cmd_v, 3),
                         speed_scale=round(st['speed_scale'], 2))
        except Exception as e:                   # never let the dashboard break a trial
            print('  (dashboard live view stopped:', e, ')'); live = None

    off = 14 if a.payload_imu == 2 else 8          # index of ax in the FIELDS order
    fail_bit = 8 if a.payload_imu == 2 else 4
    rows, n, phase = 0, 0, 'warmup'
    t0 = motion_start = motion_end = None
    end_reason = 'max_seconds'
    target = 0.0
    send('S'); send('Z')
    if not a.simulate:
        time.sleep(0.1)
    wall0 = time.monotonic()
    with open(csv_path, 'w', newline='') as fh:
        w = csv.writer(fh)
        w.writerow(['host_s'] + FIELDS + ['phase', 'target_m_s', 'cmd_m_s', 'speed_scale', 'rms_m_s2', 'state'])
        cmd_v = 0.0
        try:
            while True:
                line = ser.readline().decode('ascii', 'replace')
                if not line:
                    if time.monotonic() - wall0 > 2 and t0 is None:
                        end_reason = 'no_telemetry'; break
                    continue
                d = parse_t(line)
                if d is None:
                    if line.strip():
                        print('  <', line.strip())
                    continue
                t = d['ms'] / 1000.0
                if t0 is None:
                    t0 = t
                if d['flags'] & fail_bit:
                    end_reason = f'imu{a.payload_imu}_read_failed'; break
                acc = [d[k] / ACC_LSB_PER_G * G for k in FIELDS[off:off + 3]]
                ctl.feed_imu(acc, t)
                n += 1
                if n % 5 == 0:
                    if phase == 'warmup':
                        if t - t0 >= 2.0:     # IMU filter warmed up; enable with a zero command
                            ctl.feed_command(0.0, 0.0, t)
                            if ctl.enable(t):
                                phase = 'drive'; motion_start = t; target = a.speed
                            else:
                                end_reason = 'enable_failed:' + ctl.reason; break
                    else:
                        ctl.feed_command(target, 0.0, t)
                        v, _ = ctl.step(t)
                        if not ctl.enabled:
                            end_reason = 'controller_stop:' + ctl.reason; break
                        cmd_v = v
                        if a.drive == 'vel':
                            c = int(round(v * counts_per_m)); send(f'V,{c},{c}')
                        else:
                            p = int(round(v / a.speed * a.pwm_at_speed)); send(f'P,{p},{p}')
                st = ctl.status()
                to_live(d, st if n % 10 == 0 else None, (d['encL'] + d['encR']) / 2 / counts_per_m)
                w.writerow([f'{time.monotonic() - wall0:.3f}'] + [d[k] for k in FIELDS] +
                           [phase, f'{target:.4f}', f'{cmd_v:.4f}', f"{st['speed_scale']:.3f}",
                            f"{st['rms_m_s2']:.4f}", st['state']])
                rows += 1
                dist = (d['encL'] + d['encR']) / 2 / counts_per_m
                if phase == 'drive' and dist >= a.distance:
                    motion_end = t; end_reason = 'distance_reached'; break
                if t - t0 > a.max_seconds:
                    break
                if rows % 100 == 0:
                    print(f"t {t - t0:5.1f} s  dist {dist:5.2f} m  cmd {cmd_v:.3f} m/s  "
                          f"scale {st['speed_scale']:.2f}  rms {st['rms_m_s2']:.2f}  {st['state']}")
        except KeyboardInterrupt:
            end_reason = 'operator_stop'
        finally:
            send('S')
            ser.close()
            if lid is not None:
                lid.stop()
            if live is not None:
                try:
                    live.event(f'trial ended: {end_reason}'); live.close()
                except Exception:
                    pass
    meta.update({'end_reason': end_reason, 'rows': rows,
                 'motion_start_s': None if motion_start is None else round(motion_start - t0, 3),
                 'motion_end_s': None if motion_end is None else round(motion_end - t0, 3),
                 'journey_time_s': None if (motion_start is None or motion_end is None) else round(motion_end - motion_start, 3)})
    with open(meta_path, 'w') as fh:
        json.dump(meta, fh, indent=2)
    print(f"\n{end_reason}. Journey time: {meta['journey_time_s']}  Log: {csv_path}")
    return 0 if end_reason == 'distance_reached' else 1


if __name__ == '__main__':
    sys.exit(main())
