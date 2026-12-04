"""Shared logger for the demos: writes all sensor data to a timestamped folder and publishes the latest values
to /tmp/amr_live.json for the browser dashboard (robot_control_server.py).

Folder: ~/amr_logs/<YYYYmmdd_HHMMSS>_<name>/
  nucleo_100hz.csv   every Nucleo telemetry line: host time + all 20 fields (encoders, PWM, flags, both IMUs raw)
  lidar_scans.jsonl  one line per LiDAR scan: host time + [angle_deg, distance_m] pairs (robot frame if given)
  events.txt         state changes and notes, with host time
"""
import csv, json, math, os, time
from collections import deque

LIVE = '/tmp/amr_live.json'
FIELDS = ['ms', 'encL', 'encR', 'spdL', 'spdR', 'pwmL', 'pwmR', 'flags',
          'ax1', 'ay1', 'az1', 'gx1', 'gy1', 'gz1', 'ax2', 'ay2', 'az2', 'gx2', 'gy2', 'gz2']
LSB_PER_G, G = 8192.0, 9.80665


def parse_t(line):
    """'T,ms,...' -> dict of the 20 fields, or None."""
    if not line.startswith('T,'):
        return None
    f = line.strip().split(',')[1:]
    if len(f) != len(FIELDS):
        return None
    try:
        return dict(zip(FIELDS, (int(x) for x in f)))
    except ValueError:
        return None


class LiveLog:
    def __init__(self, name, base='~/amr_logs'):
        stamp = time.strftime('%Y%m%d_%H%M%S')
        self.dir = os.path.join(os.path.expanduser(base), f'{stamp}_{name}')
        os.makedirs(self.dir, exist_ok=True)
        self.nf = open(os.path.join(self.dir, 'nucleo_100hz.csv'), 'w', newline='')
        self.nw = csv.writer(self.nf); self.nw.writerow(['host_s'] + FIELDS)
        self.lf = open(os.path.join(self.dir, 'lidar_scans.jsonl'), 'w')
        self.ef = open(os.path.join(self.dir, 'events.txt'), 'w')
        self.t0 = time.monotonic()
        self.state = dict(name=name, log_dir=self.dir, started=stamp)
        self.n_nuc = self.n_lid = 0
        self.nuc_t, self.lid_t, self.pay = deque(maxlen=200), deque(maxlen=20), deque(maxlen=50)
        self._last_pub = self._last_flush = 0.0
        self.event(f'log started: {self.dir}')

    def _now(self):
        return time.monotonic()

    def nucleo(self, d):
        now = self._now()
        self.nw.writerow([f'{now - self.t0:.3f}'] + [d[k] for k in FIELDS])
        self.n_nuc += 1; self.nuc_t.append(now)
        g1 = [d[k] / LSB_PER_G for k in ('ax1', 'ay1', 'az1')]
        g2 = [d[k] / LSB_PER_G for k in ('ax2', 'ay2', 'az2')]
        self.pay.append(g2)
        rms = None
        if len(self.pay) >= 10:                               # vibration level: payload accel, mean removed, last 0.5 s
            m = [sum(v[i] for v in self.pay) / len(self.pay) for i in range(3)]
            rms = math.sqrt(sum(sum((v[i] - m[i]) ** 2 for i in range(3)) for v in self.pay) / len(self.pay)) * G
        rate = (len(self.nuc_t) - 1) / (self.nuc_t[-1] - self.nuc_t[0]) if len(self.nuc_t) > 1 and self.nuc_t[-1] > self.nuc_t[0] else 0
        self.state['nucleo'] = dict(rate_hz=round(rate, 1), ms=d['ms'], encL=d['encL'], encR=d['encR'],
                                    pwmL=d['pwmL'], pwmR=d['pwmR'], flags=d['flags'],
                                    driver=bool(d['flags'] & 1), timed_out=bool(d['flags'] & 2),
                                    imu1=None if d['flags'] & 4 else [round(x, 3) for x in g1],
                                    imu2=None if d['flags'] & 8 else [round(x, 3) for x in g2],
                                    payload_rms_m_s2=None if rms is None else round(rms, 3))
        self._pub(now)

    def lidar(self, pts):
        now = self._now()
        self.lf.write(json.dumps(dict(t=round(now - self.t0, 3), pts=[[round(a, 1), round(r, 3)] for a, r in pts])) + '\n')
        self.n_lid += 1; self.lid_t.append(now)
        near = min(pts, key=lambda p: p[1]) if pts else (0.0, 0.0)
        ahead = [r for a, r in pts if abs(a) <= 15]
        rate = (len(self.lid_t) - 1) / (self.lid_t[-1] - self.lid_t[0]) if len(self.lid_t) > 1 and self.lid_t[-1] > self.lid_t[0] else 0
        self.state['lidar'] = dict(rate_hz=round(rate, 1), points=len(pts), nearest_m=round(near[1], 3),
                                   nearest_deg=round(near[0], 1), ahead_m=round(min(ahead), 3) if ahead else None,
                                   farthest_m=round(max((r for _, r in pts), default=0), 3),
                                   pts=[[round(a, 1), round(r, 2)] for a, r in pts[::2]])
        self._pub(now)

    def event(self, text):
        now = self._now()
        self.ef.write(f'{now - self.t0:9.3f}  {text}\n'); self.ef.flush()
        self.state['last_event'] = text
        self._pub(now, force=True)

    def set(self, **kw):
        self.state.update(kw); self._pub(self._now())

    def _pub(self, now, force=False):
        if now - self._last_flush > 1.0:
            self.nf.flush(); self.lf.flush(); self._last_flush = now
        if not force and now - self._last_pub < 0.2:
            return
        self._last_pub = now
        self.state.update(t=time.time(), seconds=round(now - self.t0, 1), counts=dict(nucleo=self.n_nuc, lidar=self.n_lid))
        try:
            tmp = LIVE + '.tmp'
            with open(tmp, 'w') as fh:
                json.dump(self.state, fh)
            os.replace(tmp, LIVE)
        except OSError:
            pass

    def close(self):
        self.event('log closed')
        for f in (self.nf, self.lf, self.ef):
            try:
                f.close()
            except Exception:
                pass


def _wrap(a):
    return (a + 180.0) % 360.0 - 180.0


class LidarThread:
    """Read-only RPLIDAR reader for demos that only need the LiDAR for the dashboard (and logging).
    Points are in the robot frame: 0 = forward, + = left. latest() -> (points, monotonic time of the scan)."""

    def __init__(self, log=None, port='/dev/ttyUSB0', offset=0.0, ccw=False, min_m=0.15):
        import threading
        self.log, self.port, self.offset, self.ccw, self.min_m = log, port, offset, ccw, min_m
        self.lock, self.scan, self.t, self.err = threading.Lock(), [], 0.0, None
        self.stop_flag = threading.Event()
        self.thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self.thread.start(); return self

    def stop(self):
        self.stop_flag.set(); self.thread.join(timeout=3.0)

    def latest(self):
        with self.lock:
            return list(self.scan), self.t

    def _run(self):
        lid = None
        try:
            from rplidar import RPLidar
            lid = RPLidar(self.port, baudrate=115200)
            for scan in lid.iter_scans(max_buf_meas=3000, min_len=5):
                if self.stop_flag.is_set():
                    break
                pts = []
                for q, ang, dist in scan:
                    d = dist / 1000.0
                    if q == 0 or d < self.min_m:
                        continue
                    x = ang - self.offset
                    pts.append((_wrap(x if self.ccw else -x), d))
                with self.lock:
                    self.scan, self.t = pts, time.monotonic()
                if self.log is not None:
                    self.log.lidar(pts)
        except Exception as e:
            self.err = f'{type(e).__name__}: {e}'
            if self.log is not None:
                self.log.event(f'LiDAR error: {self.err}')
        finally:
            if lid is not None:
                try:
                    lid.stop(); lid.stop_motor(); lid.disconnect()
                except Exception:
                    pass
