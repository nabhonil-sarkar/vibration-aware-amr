#!/usr/bin/env python3
"""LiDAR mapping demo (BreezySLAM, scan matching only, no wheel odometry).

Carry or push the robot SLOWLY around a room (walking pace or less, turn gently). The map builds up live on the
dashboard (/map.png) and is saved when the demo ends:
    ~/amr_logs/<time>_map/map.png        the occupancy map with the path drawn on it
    ~/amr_logs/<time>_map/map.pgm        raw map (white = free, black = wall, grey = unknown)
    ~/amr_logs/<time>_map/path.csv       time, x_m, y_m, heading_deg
    plus the usual LiveLog files (lidar_scans.jsonl, events.txt)

Motors are not used. --simulate runs a SIMULATED room (offline check of the code, not a robot result).

Install on the Pi (once):
    sudo apt install -y python3-dev build-essential git python3-opencv
    pip install --break-system-packages git+https://github.com/simondlevy/BreezySLAM.git#subdirectory=python
"""
import argparse, csv, math, os, random, sys, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_log import LiveLog, parse_t  # noqa: E402
import threading  # noqa: E402

MAP_LIVE = '/tmp/amr_map.png'


def scan_to_360(scan, min_mm=150, max_mm=8000):
    """(quality, angle_deg, dist_mm) list -> 360 distances in mm (0 = no reading), one per whole degree."""
    out = [0] * 360
    for q, a, d in scan:
        if q == 0 or d < min_mm or d > max_mm:
            continue
        i = int(round(a)) % 360
        if out[i] == 0 or d < out[i]:
            out[i] = int(d)
    return out


class SimRoom:
    """SIMULATED 6 x 4 m room with a 1 m box, robot walking a loop. Not a model of a real room."""
    def __init__(self, seed=1):
        self.rng = random.Random(seed)
        self.t = 0.0
        W, Hh = 6.0, 4.0
        self.walls = [((0, 0), (W, 0)), ((W, 0), (W, Hh)), ((W, Hh), (0, Hh)), ((0, Hh), (0, 0)),
                      ((2.5, 1.5), (3.5, 1.5)), ((3.5, 1.5), (3.5, 2.5)), ((3.5, 2.5), (2.5, 2.5)), ((2.5, 2.5), (2.5, 1.5))]

    def pose(self, t):
        # rounded-rectangle loop around the box, 0.25 m/s
        cx, cy, rx, ry = 3.0, 2.0, 1.8, 1.1
        a = 0.25 * t / ((rx + ry) * 2) * 2 * math.pi * 0.8
        x, y = cx + rx * math.cos(a), cy + ry * math.sin(a)
        th = math.atan2(ry * math.cos(a), -rx * math.sin(a))
        return x, y, th

    @staticmethod
    def _ray(px, py, dx, dy, a, b):
        (x1, y1), (x2, y2) = a, b
        ex, ey = x2 - x1, y2 - y1
        den = dx * ey - dy * ex
        if abs(den) < 1e-9:
            return None
        t = ((x1 - px) * ey - (y1 - py) * ex) / den
        u = ((x1 - px) * dy - (y1 - py) * dx) / den
        return t if t > 0 and 0 <= u <= 1 else None

    def scan(self):
        time.sleep(1 / 5.5)
        self.t += 1 / 5.5
        x, y, th = self.pose(self.t)
        out = []
        for k in range(360):
            ang = math.radians(k + self.rng.uniform(-0.4, 0.4))
            world = th - ang                              # RPLidar angles run clockwise
            dx, dy = math.cos(world), math.sin(world)
            hits = [r for w in self.walls for r in [self._ray(x, y, dx, dy, *w)] if r]
            if hits:
                out.append((15, math.degrees(ang) % 360, min(hits) * 1000 + self.rng.gauss(0, 8)))
        return out


def render(slam_map, size_px, path_px, pose_px, heading_deg, cv2, np):
    img = np.frombuffer(bytes(slam_map), dtype=np.uint8).reshape(size_px, size_px)
    vis = cv2.cvtColor(img, cv2.COLOR_GRAY2BGR)
    if len(path_px) > 1:
        cv2.polylines(vis, [np.array(path_px, dtype=np.int32)], False, (255, 160, 0), 2, cv2.LINE_AA)
    x, y = pose_px
    th = math.radians(heading_deg)
    tip = (int(x + 14 * math.cos(th)), int(y + 14 * math.sin(th)))
    cv2.circle(vis, (int(x), int(y)), 6, (0, 0, 230), -1, cv2.LINE_AA)
    cv2.line(vis, (int(x), int(y)), tip, (0, 0, 230), 2, cv2.LINE_AA)
    return vis


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--seconds', type=float, default=300)
    ap.add_argument('--map-m', type=float, default=12.0, help='map width/height in metres (robot starts in the middle)')
    ap.add_argument('--map-px', type=int, default=600)
    ap.add_argument('--simulate', action='store_true', help='SIMULATED room, offline check only')
    ap.add_argument('--nucleo-port', default='/dev/ttyACM0', help='read the IMUs from the Nucleo (read-only, no motor commands)')
    ap.add_argument('--no-imu', action='store_true', help='do not read the Nucleo')
    a = ap.parse_args()

    import numpy as np
    import cv2
    from breezyslam.algorithms import RMHC_SLAM
    from breezyslam.sensors import RPLidarA1

    log = LiveLog('map_SIM' if a.simulate else 'map')
    print(f'Logging to {log.dir}')
    slam = RMHC_SLAM(RPLidarA1(), a.map_px, a.map_m)
    mapbuf = bytearray(a.map_px * a.map_px)
    m_per_px = a.map_m / a.map_px

    stop_imu = threading.Event()
    if not a.no_imu and os.path.exists(a.nucleo_port):
        def read_imu():
            try:
                import serial
                ser = serial.Serial(a.nucleo_port, 230400, timeout=0.2)
                ser.reset_input_buffer()
                log.event('IMU stream on (read-only)'); print('IMU stream on (read-only, no motor commands)')
                while not stop_imu.is_set():
                    d = parse_t(ser.readline().decode('ascii', 'replace'))
                    if d:
                        log.nucleo(d)
                ser.close()
            except Exception as e:
                log.event(f'IMU stream off: {e}'); print('IMU stream off:', e)
        threading.Thread(target=read_imu, daemon=True).start()
    else:
        print('IMU stream off (no Nucleo at', a.nucleo_port + ')')

    lidar = None
    if a.simulate:
        sim = SimRoom()
        scans = iter(sim.scan, None)
    else:
        from rplidar import RPLidar
        lidar = RPLidar(a.port, baudrate=115200)
        scans = lidar.iter_scans(max_buf_meas=3000, min_len=50)

    path_px, rows = [], []
    t0 = time.monotonic(); last_pub = 0.0; n = 0; prev = None
    log.event('mapping started' + (' (SIMULATED room)' if a.simulate else ''))
    print('MAPPING: move the robot slowly. STOP (or Ctrl+C) saves the map.')
    try:
        for scan in scans:
            now = time.monotonic()
            if now - t0 > a.seconds:
                print('time limit reached'); break
            dist = scan_to_360(scan)
            good = sum(1 for d in dist if d)
            if good < 60:                           # too few points to match against
                if prev is None:
                    continue
                dist = prev
            prev = dist
            slam.update(dist, scan_angles_degrees=list(range(360)))
            n += 1
            x_mm, y_mm, th = slam.getpos()
            px, py = x_mm / 1000 / m_per_px, y_mm / 1000 / m_per_px
            path_px.append((px, py))
            xm, ym = x_mm / 1000 - a.map_m / 2, y_mm / 1000 - a.map_m / 2
            rows.append((round(now - t0, 2), round(xm, 3), round(ym, 3), round(th, 1)))
            log.lidar([((((-ang) + 180) % 360) - 180, d / 1000) for q, ang, d in scan if q and d > 150])
            if now - last_pub > 1.0:
                slam.getmap(mapbuf)
                vis = render(mapbuf, a.map_px, path_px, (px, py), th, cv2, np)
                ok, enc = cv2.imencode('.png', vis)
                if ok:
                    tmp = MAP_LIVE + '.tmp'
                    with open(tmp, 'wb') as fh:
                        fh.write(enc.tobytes())
                    os.replace(tmp, MAP_LIVE)
                travelled = sum(math.dist(path_px[i], path_px[i - 1]) for i in range(1, len(path_px))) * m_per_px
                log.set(mode='map', state='MAPPING', map_scans=n, map_pose=[round(xm, 2), round(ym, 2), round(th)],
                        map_path_m=round(travelled, 1), map_t=round(time.time(), 1))
                print(f'{now - t0:5.0f} s  scans {n:4d}  pose x {xm:+.2f} y {ym:+.2f} m  heading {th:+.0f} deg  path {travelled:.1f} m')
                last_pub = now
    except KeyboardInterrupt:
        print('stopped')
    finally:
        stop_imu.set()
        if lidar is not None:
            try:
                lidar.stop(); lidar.stop_motor(); lidar.disconnect()
            except Exception:
                pass
        if n:
            slam.getmap(mapbuf)
            x_mm, y_mm, th = slam.getpos()
            vis = render(mapbuf, a.map_px, path_px, path_px[-1], th, cv2, np)
            cv2.imwrite(os.path.join(log.dir, 'map.png'), vis)
            raw = np.frombuffer(bytes(mapbuf), dtype=np.uint8).reshape(a.map_px, a.map_px)
            cv2.imwrite(os.path.join(log.dir, 'map.pgm'), raw)
            with open(os.path.join(log.dir, 'path.csv'), 'w', newline='') as fh:
                w = csv.writer(fh); w.writerow(['t_s', 'x_m', 'y_m', 'heading_deg']); w.writerows(rows)
            log.event(f'map saved: {n} scans' + (' (SIMULATED)' if a.simulate else ''))
            log.set(state='SAVED')
            print(f'Map saved: {os.path.join(log.dir, "map.png")}  ({n} scans)')
        log.close()


if __name__ == '__main__':
    main()
