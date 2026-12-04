#!/usr/bin/env python3
"""Mission: calibrate, explore + map + log ArUco markers, then go back to the marker positions.

Modes (one at a time; the dashboard runs them):
  --mode calibrate   ~30 s, needs 1 m clear in front. Spins left a little and drives ~30 cm, then saves
                     ~/amr_config.json: which way a left turn moves the SLAM heading, and where robot-forward is
                     in the LiDAR's own angles. Do this once (again if the LiDAR is re-mounted).
  --mode explore     wander the room on its own: drive to open space, turn away from walls, every so often spin
                     360 deg so the camera can look for markers. LiDAR SLAM builds the map; each marker seen is
                     placed on the map. Saved to ~/amr_maps/<time>/ (map, markers.json) when it ends.
  --mode map_manual  the same mapping and marker logging, but YOU drive with the arrow keys on the dashboard.
  --mode goto        load the latest map, find where the robot is (scan matched against the map), then plan a
                     path and drive to each saved marker position (--targets all | 0 2 ...).
Every mode stops when something is within --guard-m in front (someone stepping in front) and carries on when clear.

--simulate runs the same code in a SIMULATED room (sim_world.py): an offline check of the logic, not a robot result.
NOT a safety-rated controller: slow speeds, motor switch within reach, someone watching.
"""
import argparse, csv, json, math, os, queue, random, shutil, sys, threading, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_log import LiveLog, parse_t  # noqa: E402
from lidar_map import scan_to_360  # noqa: E402
import nav_core as N  # noqa: E402
import vib as V  # noqa: E402

MAP_LIVE, CAM_JPG, CAM_JSON, DRIVE = '/tmp/amr_map.png', '/tmp/amr_cam.jpg', '/tmp/amr_cam.json', '/tmp/amr_drive.json'
CONFIG = '~/amr_config.json'
STATION_NAMES = {0: 'pickup', 1: 'dropoff', 2: 'recharge', 3: 'spare'}


def atomic_write(path, data, mode='wb'):
    tmp = path + '.tmp'
    with open(tmp, mode) as fh:
        fh.write(data)
    os.replace(tmp, path)


# ----------------------------------------------------------------------------------------------- hardware / sim I/O
class Clock:
    def __init__(self, sim=None):
        self.sim = sim

    def now(self):
        return self.sim.t if self.sim else time.monotonic()


class Motors:
    """Sends P,<l>,<r> to the Nucleo at 10 Hz while moving (its 0.5 s timeout stops the motors if we die)."""

    def __init__(self, args, sim=None, log=None):
        self.a, self.sim, self.log = args, sim, log
        self.cmd = (0, 0); self.lock = threading.Lock(); self.stop_flag = threading.Event()
        self.enc = None; self.spd = None; self.spd_t = 0.0
        self.gyro_int = [0.0, 0.0, 0.0]; self._last_ms = None   # chassis IMU gyro, integrated, deg
        self.vib = None                                         # set by Mission: payload vibration monitor
        if sim is None:
            import serial
            self.ser = serial.Serial(args.nucleo_port, 230400, timeout=0.1)
            time.sleep(0.3); self.ser.reset_input_buffer()
            self.wlock = threading.Lock()
            self._w('S'); self._w(f'L,{min(1000, args.max_pwm)}')
            threading.Thread(target=self._reader, daemon=True).start()
            threading.Thread(target=self._sender, daemon=True).start()

    def _w(self, s):
        with self.wlock:
            self.ser.write((s + '\n').encode())

    def _reader(self):
        while not self.stop_flag.is_set():
            try:
                d = parse_t(self.ser.readline().decode('ascii', 'replace'))
            except Exception:
                continue
            if d:
                self.enc = (d['encL'], d['encR']); self.spd = (d['spdL'], d['spdR']); self.spd_t = time.monotonic()
                if self._last_ms is not None and 0 < d['ms'] - self._last_ms < 200 and not d['flags'] & 4:
                    dt = (d['ms'] - self._last_ms) / 1000.0
                    for i, k in enumerate(('gx1', 'gy1', 'gz1')):
                        self.gyro_int[i] += d[k] / 65.5 * dt          # MPU6050 at +-500 deg/s: 65.5 LSB per deg/s
                self._last_ms = d['ms']
                if self.vib is not None:
                    self.vib.feed(d['ms'] / 1000.0, d['ax2'], d['ay2'], d['az2'], ok=not d['flags'] & 8)
                if self.log is not None:
                    self.log.nucleo(d)

    def _sender(self):
        was_zero = True
        while not self.stop_flag.is_set():
            with self.lock:
                l, r = self.cmd
            if l or r:
                self._w(f'P,{l},{r}'); was_zero = False
            elif not was_zero:
                self._w('S'); was_zero = True
            time.sleep(0.1)

    def set(self, l, r):
        b = self.a.balance
        if b > 0:
            l *= 1 - b / 100
        elif b < 0:
            r *= 1 + b / 100
        cap = self.a.max_pwm
        l, r = int(max(-cap, min(cap, l))), int(max(-cap, min(cap, r)))
        with self.lock:
            self.cmd = (l, r)
        if self.sim is not None:
            self.sim.cmd = (l, r)

    def gyro(self):
        return list(self.sim.gyro_int) if self.sim is not None else list(self.gyro_int)

    def wheel_speed(self):
        """(left, right) encoder counts/s, or None if not fresh."""
        if self.sim is not None:
            return self.sim.spd
        return self.spd if time.monotonic() - self.spd_t < 0.3 else None

    def close(self):
        self.set(0, 0)
        if self.sim is None:
            self.stop_flag.set(); time.sleep(0.15)
            try:
                self._w('S'); time.sleep(0.05); self._w('S'); self._w('L,600'); self.ser.close()
            except Exception:
                pass


class Lidar:
    def __init__(self, args, sim=None, realtime=False):
        self.sim, self.realtime, self.q = sim, realtime, queue.Queue(maxsize=2)
        self.err = None
        if sim is None:
            from rplidar import RPLidar
            self.dev = RPLidar(args.lidar_port, baudrate=115200)
            self.stop_flag = threading.Event()
            threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        try:
            for scan in self.dev.iter_scans(max_buf_meas=3000, min_len=50):
                if self.stop_flag.is_set():
                    break
                if self.q.full():
                    try:
                        self.q.get_nowait()
                    except queue.Empty:
                        pass
                self.q.put(scan)
        except Exception as e:
            self.err = f'{type(e).__name__}: {e}'

    def next(self):
        if self.sim is not None:
            dt = 1 / 5.5
            if self.realtime:
                time.sleep(dt)
            self.sim.step(dt)
            return self.sim.lidar_scan()
        return self.q.get(timeout=1.5)

    def close(self):
        if self.sim is None:
            self.stop_flag.set()
            try:
                self.dev.stop(); self.dev.stop_motor(); self.dev.disconnect()
            except Exception:
                pass


class Camera:
    """ArUco detections (id, dist_m, bearing_rad with + = RIGHT). Real: Pi camera thread; also feeds the dashboard."""

    def __init__(self, args, sim=None, enabled=True):
        self.sim, self.enabled, self.err = sim, enabled, None
        self.lock, self.new = threading.Lock(), []
        if enabled and sim is None:
            self.stop_flag = threading.Event()
            self.a = args
            threading.Thread(target=self._run, daemon=True).start()

    def _run(self):
        cam = None
        try:
            import cv2
            sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'aruco_stations'))
            import stations as S
            from picamera2 import Picamera2
            W, H = 1014, 760
            cam = Picamera2()
            cam.configure(cam.create_video_configuration(main={'size': (W, H), 'format': 'RGB888'}))
            cam.start(); time.sleep(0.8)
            names = {i: STATION_NAMES.get(i, f'marker {i}') for i in range(50)}
            det = S.Detector(S.Camera.approximate(W, H, self.a.hfov), self.a.marker_mm / 1000.0, stations=names)
            last_pub = 0.0
            while not self.stop_flag.is_set():
                bgr = cam.capture_array('main')
                dets = det.detect(cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY))
                t = time.monotonic()
                with self.lock:
                    self.new += [dict(id=d.marker_id, dist_m=d.distance_m, bearing_rad=d.bearing_rad, t=t) for d in dets]
                if t - last_pub > 0.25:
                    vis = S.draw_detections(bgr, dets)
                    ok, buf = cv2.imencode('.jpg', cv2.resize(vis, (640, 480)), [cv2.IMWRITE_JPEG_QUALITY, 70])
                    if ok:
                        atomic_write(CAM_JPG, buf.tobytes())
                    atomic_write(CAM_JSON, json.dumps(dict(t=time.time(), dets=[
                        dict(station=d.station, id=int(d.marker_id), dist_m=round(d.distance_m, 3),
                             bearing_deg=round(math.degrees(d.bearing_rad), 1), angle_deg=round(math.degrees(d.yaw_rad), 1))
                        for d in dets])), 'w')
                    last_pub = t
        except Exception as e:
            self.err = f'{type(e).__name__}: {e}'
            print('camera off:', self.err)
        finally:
            if cam is not None:
                try:
                    cam.stop(); cam.close()
                except Exception:
                    pass

    def take(self):
        if not self.enabled:
            return []
        if self.sim is not None:
            return self.sim.camera()
        with self.lock:
            out, self.new = self.new, []
        return out

    def close(self):
        if self.enabled and self.sim is None:
            self.stop_flag.set()


# ----------------------------------------------------------------------------------------------- mission core
class Mission:
    def __init__(self, a):
        self.a = a
        self.rng = random.Random(4)
        from breezyslam.algorithms import RMHC_SLAM
        from breezyslam.sensors import RPLidarA1
        self.sim = None
        if a.simulate:
            import sim_world
            sx, sy, st = (float(v) for v in a.sim_start.split(','))
            mk = {} if a.mode == 'goto' else None             # markers removed for the go-to run
            self.sim = sim_world.SimRobot(sx, sy, math.radians(st), lidar_offset_deg=a.sim_lidar_offset, markers=mk,
                                          lidar_ccw=a.sim_lidar_ccw)
            self.sim.black = a.sim_black
            self.sim.rough = {'none': [], 'all': [(-10, -10, 20, 20)], 'strip': [(2.0, -1, 2.7, 5)],
                              'patch': [(1.75, -1, 2.05, 5)]}[a.sim_rough]
            if a.sim_person:
                px, py, t0, t1 = (float(v) for v in a.sim_person.split(','))
                self.sim.person = (px, py, t0, t1)
        self.clock = Clock(self.sim)
        tag = '_SIM' if a.simulate else ''
        self.log = LiveLog(f'{a.mode}{tag}')
        print(f'Logging to {self.log.dir}')
        self.calib = N.Calib.load(a.config)
        if a.simulate and a.mode != 'calibrate':
            self.calib = N.Calib.load(a.config + '.sim')
        if a.mode not in ('calibrate',) and not self.calib.found:
            print('WARNING: no calibration file yet; using defaults. Run --mode calibrate first.')
            self.log.event('no calibration: defaults used')
        self.hit_cell = 0.025                                # LiDAR hit counts while mapping: sharp walls for planning
        self.make_slam()
        self.motors = Motors(a, self.sim, self.log)
        self.vib = V.VibMonitor(V.load_thresholds(V.VIB_CONFIG + ('.sim' if a.simulate else '')), adaptive=a.adaptive)
        self.motors.vib = self.vib
        if a.adaptive:
            t = (f'vibration-aware speed ON: slow down above {self.vib.th["rms_enter"]:.2f} m/s2, full speed again below '
                 f'{self.vib.th["rms_release"]:.2f}, slowest {self.vib.th["minimum_scale"]:.2f} x ({self.vib.th["source"]})')
            print(t); self.log.event(t)
        self.rough = {}                                       # 0.25 m cells where the payload felt rough ground
        self.rough_cell = 0.25
        self.lidar = Lidar(a, self.sim, a.sim_realtime)
        self.camera = Camera(a, self.sim, enabled=a.mode in ('explore', 'map_manual') and not a.no_camera)
        self.book = N.MarkerBook(a.standoff_m, {i: STATION_NAMES.get(i, f'marker {i}') for i in range(50)})
        self.path, self.plan_pts, self.goals = [], [], {}
        self.map_update = a.mode in ('explore', 'map_manual', 'calibrate', 'vibe')
        self.map_frame = a.mode in ('explore', 'map_manual', 'goto')        # rough spots are kept with the saved map
        self.pose = (0.0, 0.0, 0.0); self.prev_th = None; self.dth = 0.0
        self.pts, self.raw = [], []
        self.front = 9.9; self.rear = 9.9; self.blocked = False; self.state = 'START'; self.msg = ''
        self.visit = {}
        self.last_pub = -9.0; self.t0 = self.clock.now()
        for f in (MAP_LIVE, CAM_JPG):                       # never show the previous run's picture
            try:
                os.remove(f)
            except OSError:
                pass
        self.start_pose = None
        self.blocked_since = 0.0
        self.sim_truth = []
        self.nscan, self.mask_raw, self.mask = 0, [], set()
        self.ids_ok = set()
        self.bumped = False; self.stall_t = None; self.prog_ref = None; self.bump_pts = []
        self.g_prev, self.g_bias, self.g_bias_ref, self.g_turn = None, [0.0, 0.0, 0.0], None, [0.0, 0.0, 0.0]
        ex = self.calib.extra if self.calib.found else {}
        self.g_axis = ex.get('gyro_axis') if a.mode != 'calibrate' and not a.no_gyro else None
        self.g_sign = ex.get('gyro_sign', 1)
        if self.g_axis is not None:
            self.log.event(f'gyro-aided SLAM: axis {"xyz"[self.g_axis]}, sign {self.g_sign:+d}')
        for part in a.marker_ids.replace(' ', '').split(','):
            if '-' in part:
                lo, hi = part.split('-'); self.ids_ok |= set(range(int(lo), int(hi) + 1))
            elif part:
                self.ids_ok.add(int(part))
        self.static = None                                  # goto: the saved map, so walls do not count as 'blocked'

    def make_slam(self):
        import numpy as np
        from breezyslam.algorithms import RMHC_SLAM
        from breezyslam.sensors import RPLidarA1
        a = self.a
        self.slam = RMHC_SLAM(RPLidarA1(), a.map_px, a.map_m, random_seed=7, map_quality=a.map_quality,
                              hole_width_mm=a.hole_mm, sigma_xy_mm=a.sigma_xy, max_search_iter=a.iters)
        self.mapbuf = bytearray(a.map_px * a.map_px)
        self.mpp = a.map_m / a.map_px
        self.hits = np.zeros((int(round(a.map_m / self.hit_cell)),) * 2, np.uint16)

    # -------------------------------------------------- per-scan sensing
    def sense(self):
        try:
            scan = self.lidar.next()
        except queue.Empty:
            self.motors.set(0, 0)
            raise RuntimeError('no LiDAR scans for 1.5 s' + (f' ({self.lidar.err})' if self.lidar.err else ''))
        if self.mask:
            scan = [p for p in scan if int(p[1]) % 360 not in self.mask]
        dist = scan_to_360(scan)
        now, g = self.clock.now(), self.motors.gyro()
        dth_gyro, dt = 0.0, 0.0
        if self.g_prev is not None:
            dt = now - self.g_prev[1]
            dg = [g[i] - self.g_prev[0][i] - self.g_bias[i] * dt for i in range(3)]
            if self.g_axis is not None:
                dth_gyro = self.g_sign * dg[self.g_axis]           # predicted SLAM heading change from the gyro
            self.g_turn = [self.g_turn[i] + dg[i] for i in range(3)]
        self.g_prev = (g, now)
        if self.nscan == 0:
            self.g_bias_ref = (g, now)
        elif self.nscan == 7 and self.g_bias_ref is not None and now > self.g_bias_ref[1]:
            self.g_bias = [(g[i] - self.g_bias_ref[0][i]) / (now - self.g_bias_ref[1]) for i in range(3)]
        if sum(1 for d in dist if d) >= 60:
            # BreezySLAM's update() would also de-skew the scan with the gyro rate; we only want the prediction
            ang = list(range(360))
            self.slam._scan_update(self.slam.scan_for_mapbuild, dist, (0, 0), ang)
            self.slam._scan_update(self.slam.scan_for_distance, dist, (0, 0), ang)
            self.slam._updateMapAndPointcloud(0.0, dth_gyro, self.map_update)
        x, y, th = self.slam.getpos()
        self.pose = (x / 1000, y / 1000, th)
        if self.start_pose is None:
            self.start_pose = (x, y, th)
        self.dth = 0.0 if self.prev_th is None else N.wrap180(th - self.prev_th)
        self.prev_th = th
        self.nscan += 1
        if self.nscan <= 8:                                  # robot standing still at the start: learn its own body
            self.mask_raw.append([(a, d) for q, a, d in scan if q and d > 60])
            if self.nscan == 8:
                self.build_mask()
        self.raw = [(a, d / 1000) for q, a, d in scan if q and d > 150 and int(a) % 360 not in self.mask]
        if self.map_update and self.raw:
            import numpy as np
            r = np.array(self.raw)
            w = np.radians(r[:, 0] + N.SLAM_RAW_TO_WORLD + th)
            cx = ((x / 1000 + r[:, 1] * np.cos(w)) / self.hit_cell).astype(int)
            cy = ((y / 1000 + r[:, 1] * np.sin(w)) / self.hit_cell).astype(int)
            n = self.hits.shape[0]
            ok = (cx >= 0) & (cx < n) & (cy >= 0) & (cy < n)
            np.add.at(self.hits, (cy[ok], cx[ok]), 1)
        self.pts = [(self.calib.raw_to_robot(a), d) for a, d in self.raw]
        # what is in the robot's path: points in a corridor as wide as the robot (+5 cm each side), measured from
        # the robot's FRONT EDGE (the LiDAR sits front_m behind it), not from the LiDAR
        hw = self.a.width_m / 2 + 0.05
        front = [(b, d) for b, d in self.pts
                 if d * math.cos(math.radians(b)) > 0 and abs(d * math.sin(math.radians(b))) < hw]
        if self.static is not None:                         # only things that are NOT walls on the saved map
            keep = []
            for b, d in front:
                if d >= self.a.guard_m + self.a.front_m + 0.2:
                    keep.append((b, d)); continue
                w = math.radians(self.calib.robot_to_world(th, b))
                c, r = self.static.to_cell(self.pose[0] + d * math.cos(w), self.pose[1] + d * math.sin(w))
                r0, r1, c0, c1 = max(0, r - 2), r + 3, max(0, c - 2), c + 3
                if not self.static.occ[r0:r1, c0:c1].any():
                    keep.append((b, d))
            front = keep
        self.front = min((d * math.cos(math.radians(b)) - self.a.front_m for b, d in front), default=9.9)
        rear_x = self.a.back_m
        self.rear = min((-d * math.cos(math.radians(b)) - rear_x for b, d in self.pts
                         if d * math.cos(math.radians(b)) < 0 and abs(d * math.sin(math.radians(b))) < hw), default=9.9)
        self.log.lidar(self.pts)
        if not self.path or math.dist(self.path[-1], self.pose[:2]) > 0.03:
            self.path.append(self.pose[:2])
        k = (int(self.pose[0] / 0.5), int(self.pose[1] / 0.5))
        self.visit[k] = self.visit.get(k, 0) + 1
        self.markers_from_camera()
        self.check_bump()
        self.vibration_step()
        self.publish()

    def vibration_step(self):
        if self.sim is not None:
            for t, ax, ay, az in self.sim.imu:
                self.vib.feed(t, ax, ay, az)
            self.sim.imu.clear()
        l, r = self.motors.cmd
        H = math.radians(self.heading())
        if (l + r) / 2 > 40 and self.vib.ok and self.vib.rms >= self.vib.th['rms_enter'] and self.map_frame:
            k = (int(self.pose[0] / self.rough_cell), int(self.pose[1] / self.rough_cell))
            new = k not in self.rough
            self.rough[k] = max(self.rough.get(k, 0.0), round(self.vib.rms, 3))
            if new:
                self.log.event(f'rough ground at map ({self.pose[0]:.2f}, {self.pose[1]:.2f}) m: {self.vib.rms:.2f} m/s2')
        cap = 1.0                                           # slow down BEFORE known rough ground (from the map)
        if self.a.adaptive and self.rough:
            for ahead in (0.0, 0.3, 0.6):
                k = (int((self.pose[0] + ahead * math.cos(H)) / self.rough_cell), int((self.pose[1] + ahead * math.sin(H)) / self.rough_cell))
                if k in self.rough:
                    cap = self.vib.th['minimum_scale']; break
        if cap < 1.0 and self.vib.preview_cap >= 1.0:
            self.log.event('known rough ground ahead (from the map): slowing down early')
        self.vib.preview_cap = cap

    def check_bump(self):
        """Touch sensing for things the LiDAR cannot see (matt black, glass, low): driving forward but the wheels
        stall (encoders ~0), or the SLAM position does not change. Marks an obstacle just ahead of the bumper."""
        a = self.a
        l, r = self.motors.cmd
        fwd = (l + r) / 2
        now = self.clock.now()
        straight = fwd >= 0.8 * a.min_pwm and abs(l - r) < 0.6 * fwd
        if not straight:
            self.stall_t = None; self.prog_ref = None
            return
        why = None
        sp = self.motors.wheel_speed()
        if sp is not None and max(abs(sp[0]), abs(sp[1])) < a.stall_cps:
            self.stall_t = self.stall_t or now
            if now - self.stall_t > a.stall_s:
                why = 'wheels stalled'
        else:
            self.stall_t = None
        if self.prog_ref is None:
            self.prog_ref = (self.pose[:2], now)
        elif now - self.prog_ref[1] > a.noprog_s:
            if math.dist(self.prog_ref[0], self.pose[:2]) < 0.02 and a.mode != 'vibe':   # straight passes: wheel stall only
                why = why or 'not moving'
            self.prog_ref = (self.pose[:2], now)
        if not why:
            return
        H = math.radians(self.heading())
        fx = self.a.front_m + 0.05
        pts = []
        for k in range(-4, 5):
            lat = k / 4 * (self.a.width_m / 2)
            wx = self.pose[0] + fx * math.cos(H) - lat * math.sin(H)
            wy = self.pose[1] + fx * math.sin(H) + lat * math.cos(H)
            pts.append((wx, wy))
        self.bump_pts += pts
        n = self.hits.shape[0]
        for wx, wy in pts:
            c, rr = int(wx / self.hit_cell), int(wy / self.hit_cell)
            if 0 <= c < n and 0 <= rr < n:
                self.hits[max(0, rr - 1):rr + 2, max(0, c - 1):c + 2] += 20
        self.motors.set(0, 0)
        self.bumped = True; self.stall_t = None; self.prog_ref = None
        t = f'BUMP ({why}): something the LiDAR cannot see is in front; marked it on the map'
        print(t); self.log.event(t)

    def build_mask(self):
        """LiDAR angles that are blocked by the robot itself (camera mast, cables, payload): close in most start scans."""
        hits = {}
        for sc in self.mask_raw:
            for a, d in sc:
                if d < self.a.self_mask_m * 1000:
                    hits.setdefault(int(a) % 360, 0)
                    hits[int(a) % 360] += 1
        core = {k for k, v in hits.items() if v >= 5}
        self.mask = {(k + dk) % 360 for k in core for dk in (-2, -1, 0, 1, 2)}
        if self.mask:
            t = f'ignoring {len(self.mask)} deg of LiDAR angles blocked by the robot itself (closer than {self.a.self_mask_m:.2f} m)'
            print(t); self.log.event(t)

    def heading(self):
        return self.calib.heading(self.pose[2])

    def markers_from_camera(self):
        dets = self.camera.take()
        if not dets:
            return
        if abs(self.dth) > 9:                              # turning too fast: the pose is not trustworthy
            return
        H = self.heading()
        cx = self.pose[0] + self.a.cam_fwd_m * math.cos(math.radians(H))
        cy = self.pose[1] + self.a.cam_fwd_m * math.sin(math.radians(H))
        for d in dets:
            if d['dist_m'] > self.a.marker_max_m or abs(math.degrees(d['bearing_rad'])) > 30:
                continue
            if int(d['id']) not in self.ids_ok:
                continue
            world = H - self.calib.s * math.degrees(d['bearing_rad'])
            before = len(self.book.obs.get(int(d['id']), []))
            mx, my = self.book.add(d['id'], (cx, cy), world, d['dist_m'], 1.0 / max(0.3, d['dist_m']) ** 2)
            if before + 1 == self.a.min_sightings:
                mk = self.book.summary(self.a.min_sightings).get(int(d['id']))
                if mk:
                    t = f'marker {d["id"]} found at map ({mk["x_m"]:.2f}, {mk["y_m"]:.2f}) m'
                    print(t); self.log.event(t)

    def visits(self, x, y):
        return min(1.0, self.visit.get((int(x / 0.5), int(y / 0.5)), 0) / 40.0)

    # -------------------------------------------------- motion primitives (one call per scan)
    def drive(self, l, r):
        """Apply the safety guard, then send. Forward motion is refused when something is within guard_m ahead."""
        fwd = (l + r) / 2
        if self.a.adaptive and fwd > 40 and self.vib.scale < 0.999:   # vibration-aware: same curvature, lower speed
            k = max(self.a.vib_min_pwm, fwd * self.vib.scale) / fwd
            if k < 1.0:
                l, r = l * k, r * k
        rear = self.rear
        if fwd > 40 and self.front < self.a.guard_m:
            l = r = 0
            if not self.blocked:
                t = f'BLOCKED: something {self.front:.2f} m in front of the robot, waiting'
                print(t); self.log.event(t)
            self.blocked = True
        elif fwd < -40 and rear < 0.10:
            l = r = 0
        else:
            if self.blocked and fwd > 40:
                self.log.event('path clear, carrying on')
            self.blocked = self.blocked and fwd <= 40 and self.front < self.a.guard_m
        self.motors.set(l, r)

    def turn_cmd(self, left_deg, slow=False):
        """In-place turn towards a remaining LEFT angle (deg)."""
        T = self.a.turn_pwm if abs(left_deg) > 25 and not slow else max(self.a.min_pwm, self.a.turn_pwm * 0.75)
        return (-T, T) if left_deg > 0 else (T, -T)

    def steer_to(self, tx, ty, final=False):
        """One control step towards a point. Returns distance left."""
        x, y, _ = self.pose
        d = math.hypot(tx - x, ty - y)
        want = math.degrees(math.atan2(ty - y, tx - x))
        left = self.calib.turn_left_amount(N.wrap180(want - self.heading()))
        if abs(left) > 35:
            self.drive(*self.turn_cmd(left))
        else:
            F = self.a.drive_pwm if (d > 0.35 or not final) else max(self.a.min_pwm, self.a.drive_pwm * 0.75)
            u = max(-0.45 * F, min(0.45 * F, 9.0 * left))
            self.drive(F - u, F + u)
        return d

    # -------------------------------------------------- dashboard
    def publish(self, force=False):
        now = self.clock.now()
        if not force and now - self.last_pub < (1.0 if not self.sim or self.a.sim_realtime else 5.0):
            return
        self.last_pub = now
        try:
            import cv2
            self.slam.getmap(self.mapbuf)
            vis = self.render()
            ok, enc = cv2.imencode('.png', vis)
            if ok:
                atomic_write(MAP_LIVE, enc.tobytes())
        except Exception as e:
            print('map render failed:', e)
        ms = self.book.summary(self.a.min_sightings)
        self.log.set(mode=self.a.mode, state=self.state, phase=self.msg[:60], front_m=round(min(self.front, 9.9), 2),
                     map_scans=len(self.path), map_pose=[round(self.pose[0], 2), round(self.pose[1], 2), round(self.heading())],
                     map_path_m=round(sum(math.dist(self.path[i], self.path[i - 1]) for i in range(1, len(self.path))), 1),
                     map_t=round(time.time(), 1), markers=list(ms.values()) if ms else list(self.goals.values()),
                     vib=self.vib.state(), adaptive=bool(self.a.adaptive), rough_spots=len(self.rough),
                     simulated=bool(self.sim))

    def render(self):
        import numpy as np, cv2
        img = np.frombuffer(bytes(self.mapbuf), dtype=np.uint8).reshape(self.a.map_px, self.a.map_px).copy()
        hits = self.hits if self.map_update else getattr(self, 'loaded_hits', None)
        if hits is not None:                                 # LiDAR hits drawn black: what the planner treats as walls
            up = lambda m: cv2.resize(m.astype(np.uint8), (self.a.map_px, self.a.map_px), interpolation=cv2.INTER_NEAREST) > 0
            img[up(hits >= 2)] = 90                          # seen a couple of times: dark grey (shows new things fast)
            img[up(hits >= 5)] = 25                          # confirmed: black (what the planner avoids)
        known = np.argwhere(img < 112)                     # walls seen so far
        if len(known):
            r0, c0 = known.min(axis=0); r1, c1 = known.max(axis=0)
        else:
            r0 = c0 = self.a.map_px // 2 - 50; r1 = c1 = self.a.map_px // 2 + 50
        m = int(1.0 / self.mpp)
        r0, c0 = max(0, r0 - m), max(0, c0 - m); r1, c1 = min(self.a.map_px - 1, r1 + m), min(self.a.map_px - 1, c1 + m)
        crop = img[r0:r1 + 1, c0:c1 + 1]
        sc = 640.0 / max(crop.shape)
        vis = cv2.cvtColor(cv2.resize(crop, None, fx=sc, fy=sc, interpolation=cv2.INTER_NEAREST), cv2.COLOR_GRAY2BGR)

        def P(x, y):
            return int((x / self.mpp - c0) * sc), int((y / self.mpp - r0) * sc)
        if len(self.path) > 1:
            cv2.polylines(vis, [np.array([P(*p) for p in self.path[-3000:]], np.int32)], False, (255, 160, 0), 2, cv2.LINE_AA)
        if self.plan_pts:
            cv2.polylines(vis, [np.array([P(*p) for p in [self.pose[:2]] + self.plan_pts], np.int32)], False, (230, 200, 0), 2, cv2.LINE_AA)
        for (i, j), v in self.rough.items():               # rough ground felt by the payload IMU: orange squares
            p0 = P(i * self.rough_cell, j * self.rough_cell); p1 = P((i + 1) * self.rough_cell, (j + 1) * self.rough_cell)
            ov = vis.copy(); cv2.rectangle(ov, p0, p1, (0, 140, 255), -1); vis = cv2.addWeighted(ov, 0.35, vis, 0.65, 0)
        marks = self.book.summary(self.a.min_sightings) or self.goals
        for mid, mk in marks.items():
            cv2.circle(vis, P(mk['x_m'], mk['y_m']), 9, (0, 200, 0), -1, cv2.LINE_AA)
            cv2.circle(vis, P(mk['goal_x_m'], mk['goal_y_m']), 6, (0, 200, 0), 2, cv2.LINE_AA)
            cv2.putText(vis, str(mid), (P(mk['x_m'], mk['y_m'])[0] + 11, P(mk['x_m'], mk['y_m'])[1] + 5),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 140, 0), 2, cv2.LINE_AA)
        x, y = P(*self.pose[:2]); H = math.radians(self.heading())
        col = (40, 40, 240) if not self.blocked else (0, 0, 255)
        cv2.circle(vis, (x, y), 8, col, -1, cv2.LINE_AA)
        cv2.line(vis, (x, y), (int(x + 20 * math.cos(H)), int(y + 20 * math.sin(H))), col, 3, cv2.LINE_AA)
        if self.blocked:
            cv2.circle(vis, (x, y), 18, (0, 0, 255), 2, cv2.LINE_AA)
        if self.calib.s > 0:                       # SLAM frame is mirrored relative to the room only when s = +1
            vis = cv2.flip(vis, 0)
        cv2.putText(vis, f'{self.state}  {self.msg[:48]}', (8, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (90, 90, 90), 1, cv2.LINE_AA)
        if self.sim:
            cv2.putText(vis, 'SIMULATED', (8, vis.shape[0] - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 200), 2, cv2.LINE_AA)
        return vis

    def set_state(self, st, msg=''):
        if st != self.state or msg != self.msg:
            self.state, self.msg = st, msg
            t = f'{st}: {msg}' if msg else st
            print(f'{self.clock.now() - self.t0:6.1f} s  {t}'); self.log.event(t)
            self.publish(force=True)

    def elapsed(self):
        return self.clock.now() - self.t0

    def settle(self, n):
        self.motors.set(0, 0)
        for _ in range(n):
            self.sense()

    def turn_by(self, left_deg, timeout=25.0, slow=False):
        """Turn in place by left_deg using the SLAM heading. Returns the angle actually turned (left +)."""
        done, t0 = 0.0, self.clock.now()
        while abs(left_deg - done) > 6 and self.clock.now() - t0 < timeout:
            self.drive(*self.turn_cmd(left_deg - done, slow))
            self.sense()
            done += self.calib.turn_left_amount(self.dth)
        self.motors.set(0, 0)
        return done

    # -------------------------------------------------- modes
    def run_calibrate(self):
        a = self.a
        self.set_state('CALIBRATE', 'building a first map, keep still')
        self.settle(12)
        th0 = self.pose[2]
        self.set_state('CALIBRATE', f'turning left slowly (PWM {a.cal_turn_pwm})')
        self.g_turn = [0.0, 0.0, 0.0]
        t0 = self.clock.now()
        while self.clock.now() - t0 < a.cal_turn_s:
            self.motors.set(-a.cal_turn_pwm, a.cal_turn_pwm); self.sense()
        self.settle(5)
        dth = N.wrap180(self.pose[2] - th0)
        G = list(self.g_turn)
        gi = max(range(3), key=lambda i: abs(G[i]))
        print(f'turn: SLAM {dth:+.1f} deg, gyro x/y/z {G[0]:+.1f} / {G[1]:+.1f} / {G[2]:+.1f} deg')
        if abs(dth) < 12:
            if abs(G[gi]) > 15:
                raise RuntimeError(f'the gyro says the robot turned {abs(G[gi]):.0f} deg but the LiDAR SLAM did not follow: '
                                   f'lower the calibration turn speed (--cal-turn-pwm, now {a.cal_turn_pwm})')
            raise RuntimeError(f'the SLAM heading only changed {dth:.1f} deg and the gyro {G[gi]:+.1f} deg: '
                               f'did the robot turn? motor switch on? try a higher --cal-turn-pwm (now {a.cal_turn_pwm})')
        s = 1 if dth > 0 else -1
        gyro = {}
        if abs(G[gi]) > 10 and 0.6 < abs(dth / G[gi]) < 1.6:
            gyro = dict(gyro_axis=gi, gyro_sign=1 if dth / G[gi] > 0 else -1, gyro_scale=round(abs(dth / G[gi]), 3))
        else:
            print('gyro did not match the LiDAR turn: gyro aid OFF (SLAM uses the LiDAR alone)')
        self.set_state('CALIBRATE', f'turn sign {s:+d} ({dth:+.0f} deg); driving forward')
        x0, y0, thA = self.pose
        t0 = self.clock.now()
        while self.clock.now() - t0 < a.cal_fwd_s:
            near = min((d for _, d in self.raw), default=9.9)
            if near < 0.22:
                self.set_state('CALIBRATE', 'something within 0.22 m: stopped early')
                break
            self.motors.set(a.drive_pwm, a.drive_pwm); self.sense()
        self.settle(6)
        x1, y1, thB = self.pose
        moved = math.hypot(x1 - x0, y1 - y0)
        if moved < 0.06:
            raise RuntimeError(f'the robot only moved {moved:.2f} m by the LiDAR: is it stuck, or the floor too slippery?')
        motion = math.degrees(math.atan2(y1 - y0, x1 - x0))
        th_mid = thA + N.wrap180(thB - thA) / 2
        off = N.wrap180(motion - th_mid)
        self.calib = N.Calib(s, off)
        fwd_raw = N.wrap180(off - N.SLAM_RAW_TO_WORLD)
        dur = self.elapsed()
        path = a.config + ('.sim' if self.sim else '')
        self.calib.save(path, **gyro, lidar_forward_raw_deg=round(fwd_raw, 1), turned_deg=round(dth, 1), moved_m=round(moved, 3),
                        speed_m_s_at_drive_pwm=round(moved / a.cal_fwd_s, 3), turn_deg_s_at_cal_turn_pwm=round(abs(dth) / a.cal_turn_s, 1),
                        drive_pwm=a.drive_pwm, turn_pwm=a.turn_pwm, balance=a.balance, when=time.strftime('%Y-%m-%d %H:%M'),
                        simulated=bool(self.sim))
        t = (f'CALIBRATED: left turn moves SLAM heading {"+" if s > 0 else "-"}; robot forward = LiDAR raw {fwd_raw:+.0f} deg; '
             f'moved {moved:.2f} m (~{moved / a.cal_fwd_s:.3f} m/s); gyro aid {"axis " + "xyz"[gyro["gyro_axis"]] if gyro else "OFF"}; saved {path}')
        print(t); self.log.event(t)
        self.set_state('DONE', 'calibration saved')

    def resume_map(self):
        """Carry on the latest saved map: load it, find the robot on it, keep its markers, keep mapping."""
        a = self.a
        src, meta, mb, marks, hits = self.load_map()
        self.slam.setmap(mb); self.mapbuf[:] = mb
        self.load_rough(src)
        if hits is not None and hits.shape == self.hits.shape:
            self.hits[:] = hits
        for mid, mk in marks.items():                          # saved markers count as many earlier sightings
            w = max(1.0, mk.get('sightings', 1) * 0.3)
            self.book.obs[int(mid)] = [(mk['x_m'], mk['y_m'], mk['goal_x_m'], mk['goal_y_m'], w)] * max(1, self.a.min_sightings)
        self.start_pose = tuple(meta.get('start_pose') or (0, 0, 0))
        grid = N.MapGrid(mb, a.map_px, a.map_m, robot_r=a.robot_r, hits=hits)
        t = f'resuming map {os.path.basename(src)} with markers {sorted(marks) or "none"}'
        print(t); self.log.event(t)
        self.localise(meta, grid)

    def run_explore(self):
        """Go round the room: visit viewpoints spread over the free space seen so far (planned paths, A*), spin 360 deg
        at each so the camera sees every wall from close enough. Falls back to reactive wandering if none is reachable."""
        a = self.a
        if a.resume:
            self.resume_map()
        else:
            self.set_state('EXPLORE', 'first map, keep still')
            self.settle(10)
        spots, failed = [], []
        self.look(spots)
        while self.elapsed() < a.seconds:
            if a.expect and len(self.book.summary(a.min_sightings)) >= a.expect:
                self.set_state('DONE', f'all {a.expect} markers found')
                return
            grid = self.live_grid()
            vp = self.next_viewpoint(grid, spots, failed)
            if vp is None:
                self.set_state('EXPLORE', 'no new viewpoint reachable: wandering')
                self.wander_leg()
                if self.elapsed() - spots[-1][2] > a.look_every:
                    self.look(spots)
                continue
            plan = grid.plan(self.pose[:2], vp)
            if plan is None:
                failed.append(vp); continue
            self.plan_pts = plan[1:] or [vp]
            self.set_state('EXPLORE', f'to viewpoint {len(spots) + 1} ({math.dist(self.pose[:2], vp):.1f} m away); '
                                      f'{len(self.book.summary(self.a.min_sightings))} markers so far')
            res = self.follow(grid, vp, block_wait=a.explore_block_wait)
            self.plan_pts = []
            if res == 'arrived' or math.dist(self.pose[:2], vp) < 0.35:
                self.look(spots)
            else:
                failed.append(vp)
                if res in ('stuck', 'bump'):
                    self.back_up()
        missing = f' ({len(self.book.summary(a.min_sightings))} of {a.expect} markers found)' if a.expect else ''
        self.set_state('DONE', 'time limit reached' + missing)

    def look(self, spots):
        self.set_state('LOOK', f'spinning 360 deg for the camera ({len(self.book.summary(self.a.min_sightings))} markers so far)')
        self.turn_by(360, timeout=60, slow=True)
        spots.append((self.pose[0], self.pose[1], self.elapsed()))

    def live_grid(self):
        self.slam.getmap(self.mapbuf)
        return N.MapGrid(self.mapbuf, self.a.map_px, self.a.map_m, robot_r=self.a.robot_r, hits=self.hits)

    def next_viewpoint(self, grid, spots, failed, step_m=0.5, spacing_m=1.1):
        """Nearest free spot, well clear of walls, not near anywhere we already spun or failed to reach."""
        st = max(1, int(round(step_m / grid.cell)))
        best = None
        for r in range(0, grid.n, st):
            for c in range(0, grid.n, st):
                if not grid.free[r, c] or grid.blocked[r, c] or grid.dist_m[r, c] < self.a.vp_clear_m:
                    continue
                x, y = grid.to_m(c, r)
                if any(math.hypot(x - sx, y - sy) < spacing_m for sx, sy, _ in spots):
                    continue
                if any(math.hypot(x - fx, y - fy) < 0.5 for fx, fy in failed):
                    continue
                d = math.hypot(x - self.pose[0], y - self.pose[1])
                if best is None or d < best[0]:
                    best = (d, (x, y))
        return best[1] if best else None

    def back_up(self):
        self.set_state(self.state if self.state not in ('START',) else 'EXPLORE', 'not moving: backing up')
        t1 = self.clock.now()
        while self.clock.now() - t1 < 1.5:
            self.drive(-self.a.drive_pwm, -self.a.drive_pwm); self.sense()
        self.motors.set(0, 0)
        self.bumped = False

    def wander_leg(self):
        """Reactive: pick an open direction, drive until something is close or the leg is long enough."""
        a = self.a
        pick = N.explore_choice(self.pts, self.visits, self.pose[:2], self.heading(), self.calib, self.rng,
                                half=25, min_clear=a.turn_m + a.front_m + 0.10)
        if pick is None:
            near = sorted(d for _, d in self.pts)[:3]
            self.set_state('EXPLORE', f'boxed in (nearest {", ".join(f"{d:.2f}" for d in near)} m): turning 90 deg')
            self.turn_by(90)
            return
        _, b, clear = pick
        self.turn_by(b)
        self.sense()
        if self.front < a.turn_m:
            self.turn_by(45); return
        target = self.heading()
        leg0, t0, stuck_ref = self.pose[:2], self.clock.now(), (self.pose[:2], self.clock.now())
        while self.elapsed() < a.seconds:
            if math.dist(leg0, self.pose[:2]) > a.leg_m or self.clock.now() - t0 > 40:
                break
            if self.front < a.turn_m and not (self.blocked and self.clock.now() - self.blocked_since < 6):
                break
            if self.bumped:
                self.bumped = False; self.back_up(); break
            if self.clock.now() - stuck_ref[1] > 6:
                if math.dist(stuck_ref[0], self.pose[:2]) < 0.03 and not self.blocked:
                    self.back_up(); break
                stuck_ref = (self.pose[:2], self.clock.now())
            left = self.calib.turn_left_amount(N.wrap180(target - self.heading()))
            lside = min((d for bb, d in self.pts if 50 <= bb <= 110), default=9.9)
            rside = min((d for bb, d in self.pts if -110 <= bb <= -50), default=9.9)
            if lside < 0.25:
                left -= 15
            if rside < 0.25:
                left += 15
            F = a.drive_pwm
            u = max(-0.4 * F, min(0.4 * F, 8.0 * left))
            was = self.blocked
            self.drive(F - u, F + u)
            if self.blocked and not was:
                self.blocked_since = self.clock.now()
            self.sense()
        self.motors.set(0, 0)

    def run_map_manual(self):
        a = self.a
        if a.resume:
            self.resume_map()
        else:
            self.settle(10)
        self.set_state('MAP BY HAND', 'hold the arrow keys on the dashboard; drive slowly')
        while self.elapsed() < a.seconds:
            x = z = 0.0; s = 0.5
            try:
                d = json.load(open(DRIVE))
                if time.time() - d['t'] < 0.4:
                    x, z, s = float(d['x']), float(d['z']), float(d['s'])
            except (OSError, ValueError, KeyError):
                pass
            F, T = a.drive_pwm * s * x, a.turn_pwm * max(s, 0.6) * z
            self.msg = 'driving' if (x or z) else 'waiting for keys'
            self.drive(F - T, F + T)
            self.sense()
        self.set_state('DONE', 'time limit reached')

    def face(self, hd):
        self.turn_by(self.calib.turn_left_amount(N.wrap180(hd - self.heading())), timeout=20)

    def straight(self, pwm, hd, dist, tag):
        """Drive straight along heading hd for dist metres at PWM pwm; return one row per scan of steady driving."""
        a, rows = self.a, []
        start, t0, hist = self.pose[:2], self.clock.now(), []
        blocked_t = None
        while math.dist(start, self.pose[:2]) < dist and self.clock.now() - t0 < 40:
            left = self.calib.turn_left_amount(N.wrap180(hd - self.heading()))
            u = max(-0.3 * pwm, min(0.3 * pwm, 8.0 * left))
            self.drive(pwm - u, pwm + u)
            self.sense()
            now = self.clock.now()
            if self.bumped:
                self.bumped = False; self.back_up(); break
            if self.blocked:
                blocked_t = blocked_t or now
                if now - blocked_t > 3:
                    self.set_state('VIBE', 'path blocked: cutting this pass short'); break
                continue
            blocked_t = None
            hist.append((now, self.pose[0], self.pose[1]))
            while hist and hist[0][0] < now - 1.0:
                hist.pop(0)
            if now - t0 > 0.8 and len(hist) > 2 and hist[-1][0] > hist[0][0]:
                spd = math.dist(hist[0][1:], hist[-1][1:]) / (hist[-1][0] - hist[0][0])
                l, r = self.motors.cmd
                P0, H0 = self.vibe_ref
                along = (self.pose[0] - P0[0]) * math.cos(math.radians(H0)) + (self.pose[1] - P0[1]) * math.sin(math.radians(H0))
                rows.append(dict(t=round(now - self.t0, 2), pwm_set=pwm, pwm_cmd=round((l + r) / 2), pass_=tag[1], leg=tag[2],
                                 along_m=round(along, 3),
                                 rms=self.vib.rms if self.vib.ok else None, rms20=round(self.vib.rms20, 4) if self.vib.ok else None,
                                 tilt=self.vib.tilt_deg, scale=round(self.vib.scale, 3),
                                 speed=round(spd, 4), x=round(self.pose[0], 3), y=round(self.pose[1], 3)))
        self.motors.set(0, 0)
        self.settle(3)
        return rows

    def rough_zone(self, rows, pwms):
        """Where along the pass the rough patch is: given (--rough-from-m/--rough-to-m), or found from the data:
        5 cm bins whose median vibration over all passes is clearly above the flat level."""
        a = self.a
        if a.rough_from_m is not None and a.rough_to_m is not None:
            return (min(a.rough_from_m, a.rough_to_m), max(a.rough_from_m, a.rough_to_m), 'given')
        if a.surface == 'flat' or not rows:
            return None
        flat = None
        try:                                               # the latest flat baseline gives the flat level
            import glob
            for f in sorted(glob.glob(os.path.expanduser('~/amr_vibration/baselines/*.json'))):
                d = json.load(open(f))
                if d.get('surface') == 'flat' and not d.get('adaptive') and bool(d.get('simulated')) == bool(self.sim):
                    flat = max(v['rms']['p95'] for v in d['by_pwm'].values() if v.get('rms'))
        except (OSError, ValueError, KeyError):
            flat = None
        # per 5 cm bin: each pass's peak there, then the median over passes (a jolt that happens EVERY pass)
        peaks = {}
        for r in rows:
            if r['rms'] is not None:
                key = (int(math.floor(r['along_m'] / 0.05)), r['pwm_set'], r['pass_'], r['leg'])
                peaks[key] = max(peaks.get(key, 0.0), r['rms'])
        bins = {}
        for (b, *_), v in peaks.items():
            bins.setdefault(b, []).append(v)
        med = {k: sorted(v)[len(v) // 2] for k, v in bins.items() if len(v) >= 3}
        if not med:
            return None
        allv = sorted(med.values())
        level = (flat * 1.15) if flat else allv[len(allv) // 2] * 1.6
        hot = sorted(k for k, m in med.items() if m > level)
        if not hot:
            return None
        best, cur = [hot[0]], [hot[0]]                     # longest group of hot bins (gaps up to 30 cm: a smooth sheet
        for k in hot[1:]:                                  # between two jolting edges is still the patch)
            cur = cur + [k] if k - cur[-1] <= 6 else [k]
            if len(cur) > len(best) or (len(cur) == len(best) and cur[-1] - cur[0] > best[-1] - best[0]):
                best = cur
        return (round(best[0] * 0.05, 2), round((best[-1] + 1) * 0.05, 2),
                f'found from the data: vibration above {level:.2f} m/s2' + (' (1.15 x flat p95)' if flat else ''))

    def run_vibe(self):
        """Vibration baseline: straight passes out and back at one or more speeds on one surface."""
        a = self.a
        pwms = [int(x) for x in a.pwms.replace(',', ' ').split()]
        if not pwms or any(not 0 < p <= 1000 for p in pwms):
            raise RuntimeError('--pwms must be numbers 1..1000, e.g. "500 700 900"')
        self.set_state('VIBE', f'{a.surface}: keep still (IMU reference)')
        self.settle(12)
        if not self.vib.ok:
            raise RuntimeError('no payload IMU data (IMU 2): check its wiring and reset the Nucleo')
        H0 = self.heading()
        self.vibe_ref = (self.pose[:2], H0)                # 'along' = distance along the out-pass line, same every pass
        rows = []
        for pwm in pwms:
            for p in range(a.passes):
                for leg, hd in ((0, H0), (1, N.wrap180(H0 + 180))):
                    self.face(hd)
                    self.set_state('VIBE', f'{a.surface} PWM {pwm}: pass {p + 1}/{a.passes} {"out" if leg == 0 else "back"}')
                    rows += self.straight(pwm, hd, a.shuttle_m, (pwm, p, leg))
        self.face(H0)
        out = dict(metric='payload accel RMS 0.5 s, band 1-45 Hz (rms20 = 1-20 Hz)', surface=a.surface, adaptive=bool(a.adaptive), when=time.strftime('%Y-%m-%d %H:%M'), simulated=bool(self.sim),
                   shuttle_m=a.shuttle_m, passes=a.passes, thresholds=self.vib.th if a.adaptive else None, by_pwm={})
        lines = [f'{"PWM":>5} {"n":>4} {"RMS mean":>9} {"p50":>6} {"p95":>6} {"max":>6}  {"tilt mean":>9} {"tilt p95":>8}  {"speed m/s":>9}']
        zone = self.rough_zone(rows, pwms)
        if zone:
            out['zone_m'] = zone
            lines.insert(0, f'rough patch: {zone[0]:.2f} to {zone[1]:.2f} m along the pass ({zone[2]}); '
                            'on = on the patch, off = flat parts of the same passes')
        for pwm in pwms:
            R = [r for r in rows if r['pwm_set'] == pwm]
            st = dict(rms=V.stats([r['rms'] for r in R]), rms20=V.stats([r['rms20'] for r in R]), tilt=V.stats([r['tilt'] for r in R]),
                      speed=V.stats([r['speed'] for r in R]), scale=V.stats([r['scale'] for r in R]),
                      pwm_cmd=V.stats([r['pwm_cmd'] for r in R]))
            if zone:
                on = [r for r in R if zone[0] <= r['along_m'] <= zone[1]]
                off = [r for r in R if not (zone[0] - 0.1 <= r['along_m'] <= zone[1] + 0.1)]
                st.update(rms_on=V.stats([r['rms'] for r in on]), rms_off=V.stats([r['rms'] for r in off]),
                          tilt_on=V.stats([r['tilt'] for r in on]), speed_on=V.stats([r['speed'] for r in on]),
                          speed_off=V.stats([r['speed'] for r in off]))
            out['by_pwm'][str(pwm)] = st
            if st['rms']:
                lines.append(f'{pwm:5d} {st["rms"]["n"]:4d} {st["rms"]["mean"]:9.3f} {st["rms"]["p50"]:6.3f} {st["rms"]["p95"]:6.3f} '
                             f'{st["rms"]["max"]:6.3f}  {st["tilt"]["mean"]:9.2f} {st["tilt"]["p95"]:8.2f}  {st["speed"]["mean"]:9.3f}')
            else:
                lines.append(f'{pwm:5d}    0  (no steady driving recorded)')
            for part in ('on', 'off'):
                q = st.get('rms_' + part)
                if q:
                    sp = st.get('speed_' + part)
                    lines.append(f'  {part:>3} {q["n"]:4d} {q["mean"]:9.3f} {q["p50"]:6.3f} {q["p95"]:6.3f} {q["max"]:6.3f}'
                                 + (f'  {"":>9} {"":>8}  {sp["mean"]:9.3f}' if sp else ''))
        root = os.path.expanduser('~/amr_vibration/baselines'); os.makedirs(root, exist_ok=True)
        name = f'{time.strftime("%Y%m%d_%H%M%S")}_{a.surface}{"_adaptive" if a.adaptive else ""}{"_SIM" if self.sim else ""}'
        json.dump(out, open(os.path.join(root, name + '.json'), 'w'), indent=1)
        with open(os.path.join(root, name + '.csv'), 'w', newline='') as fh:
            if rows:
                w = csv.DictWriter(fh, fieldnames=list(rows[0])); w.writeheader(); w.writerows(rows)
        for f in ('.json', '.csv'):
            shutil.copy(os.path.join(root, name + f), os.path.join(self.log.dir, 'baseline' + f))
        print('\n'.join(lines)); print(f'saved {os.path.join(root, name)}.json/.csv')
        self.log.event(f'baseline saved: {name}')
        self.set_state('DONE', f'{a.surface} baseline saved')

    def load_map(self):
        src = os.path.expanduser(self.a.map_dir) if self.a.map_dir else None
        if not src:
            latest = os.path.expanduser(f'~/amr_maps/latest{"_sim" if self.sim else ""}.txt')
            if not os.path.exists(latest):
                raise RuntimeError('no saved map yet: run Explore or Map by hand first')
            src = open(latest).read().strip()
        meta = json.load(open(os.path.join(src, 'meta.json')))
        if meta['map_px'] != self.a.map_px or abs(meta['map_m'] - self.a.map_m) > 1e-6:
            self.a.map_px, self.a.map_m = int(meta['map_px']), float(meta['map_m'])     # use the saved map's size
            self.make_slam()
        mb = bytearray(open(os.path.join(src, 'map.raw'), 'rb').read())
        marks = {int(k): v for k, v in json.load(open(os.path.join(src, 'markers.json'))).items()}
        hits = None
        if os.path.exists(os.path.join(src, 'hits.npy')):
            import numpy as np
            hits = np.load(os.path.join(src, 'hits.npy'))
        return src, meta, mb, marks, hits

    def localise(self, meta, grid):
        """Find the robot on a loaded map (LiDAR scan matched to it), then let SLAM track from there."""
        import pybreezyslam as pb
        a = self.a
        keep, self.map_update = self.map_update, False      # never draw into the map before we know where we are
        self.motors.set(0, 0)
        scan = None
        for _ in range(3):
            scan = self.lidar.next()
        dist = scan_to_360(scan)
        if a.start == 'mapstart':
            sp = meta['start_pose']
            self.slam.position = pb.Position(*sp)
            self.set_state('LOCALISE', 'using the mapping start point')
        else:
            self.set_state('LOCALISE', 'matching the LiDAR scan to the saved map')
            t0 = time.monotonic()
            r = N.relocalise([(an, d / 1000) for q, an, d in scan if q and d > 150], grid)
            if r is None:
                raise RuntimeError('re-localisation failed: no free space in the map')
            x, y, th, score, ratio = r
            self.slam.position = pb.Position(x, y, th)
            conf = 'clear' if ratio < 0.90 else ('close second' if ratio < 0.98 else 'AMBIGUOUS')
            t = f'localised at ({x / 1000:.2f}, {y / 1000:.2f}) m, {th:.0f} deg; match {conf} (ratio {ratio:.2f}, {time.monotonic() - t0:.1f} s)'
            print(t); self.log.event(t)
            if conf == 'AMBIGUOUS' and not a.force:
                raise RuntimeError('the room looks the same from two places, so the position is ambiguous: move the robot '
                                   'somewhere less symmetric and try again, or put it back where mapping began and use start = mapstart')
        self.prev_th = None
        for _ in range(6):
            self.sense()
        self.set_state('LOCALISED', f'check the arrow on the map; starting in {a.wait_s:.0f} s')
        t0 = self.clock.now()
        while self.clock.now() - t0 < a.wait_s:
            self.sense()
        self.map_update = keep

    def run_goto(self):
        import pybreezyslam as pb
        a = self.a
        src, meta, mb, marks, hits = self.load_map()
        self.loaded_hits = hits
        self.load_rough(src); self.map_src = src
        self.slam.setmap(mb); self.mapbuf[:] = mb
        self.goals = marks
        grid = N.MapGrid(mb, a.map_px, a.map_m, robot_r=a.robot_r, hits=hits)
        self.static = N.MapGrid(mb, a.map_px, a.map_m, robot_r=a.robot_r, hits=hits)
        print(f'map {src}: {len(marks)} markers: ' + ', '.join(f'{k} ({v["name"]})' for k, v in sorted(marks.items())))
        if not marks:
            raise RuntimeError('the saved map has no markers')
        ids = sorted(marks) if a.targets.strip().lower() in ('all', '') else [int(t) for t in a.targets.replace(',', ' ').split()]
        missing = [i for i in ids if i not in marks]
        if missing:
            raise RuntimeError(f'not in the saved map: {missing}; saved: {sorted(marks)}')
        self.localise(meta, grid)
        results = []
        for mid in ids:
            mk = marks[mid]
            ok = self.go_to(grid, mid, mk)
            results.append((mid, ok))
            if ok:
                truth = ''
                if self.sim is not None and mid in __import__('sim_world').MARKERS:
                    tx, ty, _ = __import__('sim_world').MARKERS[mid]
                    dm = math.hypot(tx - self.sim.x, ty - self.sim.y)
                    face = abs(N.wrap180(math.degrees(math.atan2(ty - self.sim.y, tx - self.sim.x) - self.sim.th)))
                    truth = f' [SIM truth: {dm:.2f} m from the marker, facing error {face:.0f} deg]'
                    self.sim_truth.append((mid, dm, face))
                self.set_state('ARRIVED', f'at marker {mid} ({mk["name"]}): waiting {a.dwell_s:.0f} s{truth}')
                t0 = self.clock.now()
                while self.clock.now() - t0 < a.dwell_s:
                    self.motors.set(0, 0); self.sense()
        self.plan_pts = []
        try:
            self.save_rough(self.map_src)
        except OSError:
            pass
        t = 'results: ' + ', '.join(f'marker {m} {"reached" if ok else "NOT reached"}' for m, ok in results)
        print(t); self.log.event(t)
        self.set_state('DONE', t[9:])
        return results

    def go_to(self, grid, mid, mk):
        a = self.a
        goal = (mk['goal_x_m'], mk['goal_y_m'])
        tries, t_start = 0, self.clock.now()
        while tries < 4 and self.clock.now() - t_start < a.goal_timeout:
            tries += 1
            plan = grid.plan(self.pose[:2], goal)
            if plan is None:
                self.set_state('GOTO', f'no path to marker {mid}; waiting 3 s and retrying')
                t0 = self.clock.now()
                while self.clock.now() - t0 < 3:
                    self.motors.set(0, 0); self.sense()
                grid.inflate(a.robot_r)
                continue
            self.plan_pts = plan[1:] or [goal]
            self.set_state('GOTO', f'marker {mid} ({mk["name"]}): {len(self.plan_pts)} legs, '
                                   f'{sum(math.dist(plan[i], plan[i - 1]) for i in range(1, len(plan))):.1f} m')
            res = self.follow(grid, goal)
            if res == 'arrived':
                face = mk['face_deg']
                left = self.calib.turn_left_amount(N.wrap180(face - self.heading()))
                self.turn_by(left, timeout=15, slow=True)
                self.plan_pts = []
                return True
            if res == 'blocked':                      # obstacle stayed put: plan around what the LiDAR sees
                H = self.heading()
                extra = []
                for b, d in self.pts:
                    if d < 1.2:
                        w = math.radians(self.calib.robot_to_world(self.pose[2], b))
                        extra.append((self.pose[0] + d * math.cos(w), self.pose[1] + d * math.sin(w)))
                grid.inflate(a.robot_r, extra)
                self.set_state('GOTO', f'path blocked for {a.block_wait_s:.0f} s: re-planning around it')
            elif res in ('stuck', 'bump'):
                if self.bump_pts:
                    grid.inflate(a.robot_r, self.bump_pts)
                self.set_state('GOTO', 'not moving: backing up and re-planning')
                t1 = self.clock.now()
                while self.clock.now() - t1 < 1.5:
                    self.drive(-a.drive_pwm, -a.drive_pwm); self.sense()
                self.motors.set(0, 0)
        self.set_state('GOTO', f'gave up on marker {mid}')
        grid.inflate(a.robot_r)
        return False

    def follow(self, grid, goal, block_wait=None):
        a = self.a
        block_wait = a.block_wait_s if block_wait is None else block_wait
        stuck_ref, blocked_t = (self.pose[:2], self.clock.now()), None
        while self.plan_pts:
            tx, ty = self.plan_pts[0]
            final = len(self.plan_pts) == 1
            d = math.hypot(tx - self.pose[0], ty - self.pose[1])
            if d < (a.arrive_m if final else 0.15):
                self.plan_pts.pop(0)
                continue
            self.steer_to(tx, ty, final)
            self.sense()
            now = self.clock.now()
            if self.bumped:
                self.bumped = False
                return 'bump'
            if self.blocked:
                blocked_t = blocked_t or now
                if now - blocked_t > block_wait:
                    self.motors.set(0, 0)
                    return 'blocked'
                stuck_ref = (self.pose[:2], now)
                continue
            blocked_t = None
            if now - stuck_ref[1] > 6:
                if math.dist(stuck_ref[0], self.pose[:2]) < 0.03 and abs(self.dth) < 1:
                    return 'stuck'
                stuck_ref = (self.pose[:2], now)
            if now - self.t0 > a.seconds:
                return 'timeout'
        self.motors.set(0, 0)
        return 'arrived'

    # -------------------------------------------------- save
    def save_map(self):
        import numpy as np, cv2
        self.slam.getmap(self.mapbuf)
        stamp = time.strftime('%Y%m%d_%H%M%S')
        root = os.path.expanduser('~/amr_maps')
        out = os.path.join(root, f'{stamp}_{self.a.mode}{"_SIM" if self.sim else ""}')
        os.makedirs(out, exist_ok=True)
        open(os.path.join(out, 'map.raw'), 'wb').write(bytes(self.mapbuf))
        np.save(os.path.join(out, 'hits.npy'), self.hits)
        img = np.frombuffer(bytes(self.mapbuf), dtype=np.uint8).reshape(self.a.map_px, self.a.map_px)
        cv2.imwrite(os.path.join(out, 'map.pgm'), img)
        cv2.imwrite(os.path.join(out, 'map.png'), self.render())
        ms = self.book.summary(self.a.min_sightings)
        json.dump({str(k): v for k, v in ms.items()}, open(os.path.join(out, 'markers.json'), 'w'), indent=1)
        meta = dict(map_px=self.a.map_px, map_m=self.a.map_m, start_pose=list(self.start_pose or (0, 0, 0)),
                    calib=dict(turn_sign=self.calib.s, heading_offset_deg=self.calib.off), mode=self.a.mode,
                    scans=len(self.path), simulated=bool(self.sim), saved=stamp,
                    slam=dict(map_quality=self.a.map_quality, hole_mm=self.a.hole_mm, sigma_xy=self.a.sigma_xy, iters=self.a.iters))
        json.dump(meta, open(os.path.join(out, 'meta.json'), 'w'), indent=1)
        self.save_rough(out)
        with open(os.path.join(out, 'path.csv'), 'w', newline='') as fh:
            w = csv.writer(fh); w.writerow(['x_m', 'y_m']); w.writerows([(round(x, 3), round(y, 3)) for x, y in self.path])
        open(os.path.join(root, f'latest{"_sim" if self.sim else ""}.txt'), 'w').write(out)
        for f in ('map.png', 'markers.json', 'meta.json', 'path.csv'):        # also in the log folder (dashboard download)
            shutil.copy(os.path.join(out, f), os.path.join(self.log.dir, f))
        t = f'map saved: {out} ({len(ms)} markers: {", ".join(str(k) for k in sorted(ms)) or "none"})'
        print(t); self.log.event(t)
        return out

    def save_rough(self, folder):
        json.dump(dict(cell_m=self.rough_cell, cells=[[i, j, v] for (i, j), v in self.rough.items()]),
                  open(os.path.join(folder, 'rough.json'), 'w'))

    def load_rough(self, folder):
        try:
            d = json.load(open(os.path.join(folder, 'rough.json')))
            self.rough = {(int(i), int(j)): float(v) for i, j, v in d['cells']}
            if self.rough:
                self.log.event(f'{len(self.rough)} rough spots known from the saved map')
        except (OSError, ValueError, KeyError):
            pass

    def run(self):
        try:
            if self.a.mode == 'calibrate':
                self.run_calibrate()
            elif self.a.mode == 'explore':
                self.run_explore()
            elif self.a.mode == 'map_manual':
                self.run_map_manual()
            elif self.a.mode == 'vibe':
                self.run_vibe()
            else:
                return self.run_goto()
        except KeyboardInterrupt:
            print('stopped'); self.log.event('stopped')
        except RuntimeError as e:
            print('ERROR:', e); self.log.event(f'ERROR: {e}'); self.state = 'ERROR'
            raise SystemExit(1)
        finally:
            self.motors.close()
            if self.a.mode in ('explore', 'map_manual') and len(self.path) > 5:
                try:
                    self.save_map()
                except Exception as e:
                    print('could not save the map:', e)
            self.publish(force=True)
            self.lidar.close(); self.camera.close(); self.log.close()


def build_args(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--mode', choices=['calibrate', 'explore', 'map_manual', 'goto', 'vibe'], required=True)
    ap.add_argument('--adaptive', action='store_true', help='vibration-aware speed: slow down when the payload shakes')
    ap.add_argument('--vib-min-pwm', type=int, default=350, help='adaptive: never slower than this PWM while driving')
    ap.add_argument('--surface', default='flat', help='vibe: label for this baseline, e.g. flat or cardboard')
    ap.add_argument('--pwms', default='900', help='vibe: drive PWM(s) to test, e.g. "500 700 900"')
    ap.add_argument('--passes', type=int, default=3, help='vibe: out-and-back passes per PWM')
    ap.add_argument('--shuttle-m', type=float, default=1.5, help='vibe: length of each straight pass')
    ap.add_argument('--sim-rough', choices=['none', 'all', 'strip', 'patch'], default='none', help='simulated rough ground')
    ap.add_argument('--rough-from-m', type=float, default=None, help='vibe: rough patch starts this far along the pass')
    ap.add_argument('--rough-to-m', type=float, default=None, help='vibe: rough patch ends this far along the pass')
    ap.add_argument('--seconds', type=float, default=300)
    ap.add_argument('--targets', default='all', help='goto: "all" or marker ids, e.g. "0 2"')
    ap.add_argument('--start', choices=['auto', 'mapstart'], default='auto',
                    help='goto: auto = find the robot on the map from the LiDAR; mapstart = robot is where mapping began')
    ap.add_argument('--map-dir', default='', help='goto: a saved map folder (default: the latest)')
    ap.add_argument('--nucleo-port', default='/dev/ttyACM0'); ap.add_argument('--lidar-port', default='/dev/ttyUSB0')
    ap.add_argument('--drive-pwm', type=int, default=900); ap.add_argument('--turn-pwm', type=int, default=900)
    ap.add_argument('--min-pwm', type=int, default=450, help='slowest PWM that still moves the robot')
    ap.add_argument('--max-pwm', type=int, default=1000)
    ap.add_argument('--balance', type=float, default=10.0, help='straight-line trim %%, as in manual drive')
    ap.add_argument('--guard-m', type=float, default=0.20, help='stop if anything is this close to the FRONT EDGE')
    ap.add_argument('--front-m', type=float, default=0.20, help='LiDAR centre to the robot\'s front edge')
    ap.add_argument('--back-m', type=float, default=0.10, help='LiDAR centre to the robot\'s back edge')
    ap.add_argument('--width-m', type=float, default=0.26, help='robot width')
    ap.add_argument('--stall-cps', type=float, default=80, help='bump: wheel speed (counts/s) below this = stalled')
    ap.add_argument('--stall-s', type=float, default=0.8, help='bump: stalled this long while driving forward')
    ap.add_argument('--noprog-s', type=float, default=4.0, help='bump: no SLAM progress for this long while driving forward')
    ap.add_argument('--sim-black', action='store_true', help='simulated table invisible to the LiDAR')
    ap.add_argument('--force', action='store_true', help='goto: carry on even if the position match is ambiguous')
    ap.add_argument('--guard-deg', type=float, default=25.0, help='half-width of the front guard sector')
    ap.add_argument('--explore-block-wait', type=float, default=3.0, help='explore: seconds blocked before trying elsewhere')
    ap.add_argument('--min-sightings', type=int, default=3, help='a marker counts only after this many sightings')
    ap.add_argument('--marker-ids', default='0-9', help='marker ids to accept, e.g. "0-3" or "0,1,2,5"')
    ap.add_argument('--turn-m', type=float, default=0.30, help='explore: pick a new direction when the front edge is this close')
    ap.add_argument('--vp-clear-m', type=float, default=0.50, help='explore: viewpoints at least this far from walls')
    ap.add_argument('--self-mask-m', type=float, default=0.25, help='LiDAR points closer than this at start = the robot itself')
    ap.add_argument('--leg-m', type=float, default=1.8, help='explore: longest straight leg')
    ap.add_argument('--look-every', type=float, default=25.0, help='explore: seconds between 360 deg camera spins')
    ap.add_argument('--expect', type=int, default=0, help='explore: stop early once this many markers are found (0 = off)')
    ap.add_argument('--resume', action='store_true', help='explore / map_manual: carry on the latest saved map and its markers')
    ap.add_argument('--robot-r', type=float, default=0.26, help='planning: distance kept between the LiDAR and walls')
    ap.add_argument('--standoff-m', type=float, default=0.50, help='goal point distance in front of each marker')
    ap.add_argument('--arrive-m', type=float, default=0.12)
    ap.add_argument('--dwell-s', type=float, default=4.0); ap.add_argument('--wait-s', type=float, default=4.0)
    ap.add_argument('--block-wait-s', type=float, default=8.0); ap.add_argument('--goal-timeout', type=float, default=180)
    ap.add_argument('--cam-fwd-m', type=float, default=0.08); ap.add_argument('--marker-max-m', type=float, default=3.5)
    ap.add_argument('--marker-mm', type=float, default=100.0); ap.add_argument('--hfov', type=float, default=66.0)
    ap.add_argument('--no-camera', action='store_true')
    ap.add_argument('--cal-turn-pwm', type=int, default=600, help='calibration: slow turn so the SLAM keeps up')
    ap.add_argument('--no-gyro', action='store_true', help='do not use the chassis gyro to help the SLAM in turns')
    ap.add_argument('--cal-turn-s', type=float, default=3.0); ap.add_argument('--cal-fwd-s', type=float, default=3.0)
    ap.add_argument('--config', default=CONFIG)
    ap.add_argument('--map-px', type=int, default=1600); ap.add_argument('--map-m', type=float, default=16.0,
                    help='map width in metres; the robot starts in the middle, so a room up to ~7 m from the start fits')
    ap.add_argument('--map-quality', type=int, default=10); ap.add_argument('--hole-mm', type=int, default=150)
    ap.add_argument('--sigma-xy', type=float, default=40); ap.add_argument('--iters', type=int, default=4000)
    ap.add_argument('--simulate', action='store_true', help='SIMULATED room (offline logic check, not a robot result)')
    ap.add_argument('--sim-start', default='1.0,1.0,20', help='simulated start x,y,heading_deg')
    ap.add_argument('--sim-lidar-offset', type=float, default=0.0); ap.add_argument('--sim-lidar-ccw', action='store_true')
    ap.add_argument('--sim-person', default='', help='simulated person x,y,t_from,t_to (a 0.3 m box)')
    ap.add_argument('--sim-realtime', action='store_true')
    a = ap.parse_args(argv)
    for k in ('drive_pwm', 'turn_pwm', 'min_pwm', 'max_pwm'):
        if not 0 < getattr(a, k) <= 1000:
            ap.error(f'--{k.replace("_", "-")} must be 1..1000')
    if not -50 <= a.balance <= 50:
        ap.error('--balance must be -50..50')
    return a


def main(argv=None):
    a = build_args(argv)
    m = Mission(a)
    return m.run(), m


if __name__ == '__main__':
    main()
