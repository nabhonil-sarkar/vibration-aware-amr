#!/usr/bin/env python3
"""Live terminal dashboard for the Vibration-Aware AMR: camera + ArUco, RPLIDAR A1 and the Nucleo (IMUs, encoders).

Runs on the Raspberry Pi 5 from software/aruco_stations (it imports stations.py from this folder).
Each sensor runs in its own thread; a missing or failing sensor shows as OFFLINE and the rest keep going.
Nothing is sent to the motors: the Nucleo is only read.

    cd ~/aruco_stations
    python3 sensor_dashboard.py                      # all sensors
    python3 sensor_dashboard.py --no-lidar           # skip the LiDAR
    python3 sensor_dashboard.py --marker-mm 100 --log dashboard_log.csv

Ctrl+C to quit.
"""
import argparse, csv, math, os, sys, threading, time

G = 9.80665
FIELDS = ['ms', 'encL', 'encR', 'spdL', 'spdR', 'pwmL', 'pwmR', 'flags',
          'ax1', 'ay1', 'az1', 'gx1', 'gy1', 'gz1', 'ax2', 'ay2', 'az2', 'gx2', 'gy2', 'gz2']


class Panel:
    def __init__(self, name):
        self.name, self.lock, self.status, self.data, self.err = name, threading.Lock(), 'starting', {}, ''

    def set(self, **kw):
        with self.lock:
            self.data.update(kw)
            self.status = 'OK'

    def fail(self, msg):
        with self.lock:
            self.status, self.err = 'OFFLINE', msg

    def snap(self):
        with self.lock:
            return self.status, dict(self.data), self.err


def camera_thread(p, a, stop):
    try:
        import cv2
        import stations as S
        from picamera2 import Picamera2
        cam = Picamera2()
        cam.configure(cam.create_video_configuration(main={'size': (a.width, a.height), 'format': 'RGB888'}))
        cam.start(); time.sleep(1.0)
        model = S.Camera.approximate(a.width, a.height, a.hfov)
        det = S.Detector(model, a.marker_mm / 1000.0)
        n, t0 = 0, time.monotonic()
        while not stop.is_set():
            gray = cv2.cvtColor(cam.capture_array('main'), cv2.COLOR_BGR2GRAY)
            dets = det.detect(gray)
            n += 1
            fps = n / max(1e-3, time.monotonic() - t0)
            p.set(fps=fps, frames=n,
                  markers=[(d.marker_id, d.station, d.distance_m, math.degrees(d.bearing_rad)) for d in dets])
        cam.stop()
    except Exception as e:
        p.fail(f'{type(e).__name__}: {e}')


def lidar_thread(p, a, stop):
    lidar = None
    try:
        from rplidar import RPLidar
        lidar = RPLidar(a.lidar_port, baudrate=115200)
        info = lidar.get_info(); health = lidar.get_health()
        p.set(model=info.get('model'), health=health[0])
        n, t0 = 0, time.monotonic()
        for scan in lidar.iter_scans(max_buf_meas=3000, min_len=5):
            if stop.is_set():
                break
            n += 1
            pts = [(ang, dist) for q, ang, dist in scan if dist > 0]
            near = min(pts, key=lambda x: x[1]) if pts else (0, 0)
            ahead = [d for ang, d in pts if ang <= 15 or ang >= 345]
            p.set(scans=n, rate=n / max(1e-3, time.monotonic() - t0), points=len(pts),
                  near_mm=near[1], near_deg=near[0], far_mm=max((d for _, d in pts), default=0),
                  ahead_mm=min(ahead) if ahead else None)
    except Exception as e:
        p.fail(f'{type(e).__name__}: {e}')
    finally:
        if lidar is not None:
            try:
                lidar.stop(); lidar.stop_motor(); lidar.disconnect()
            except Exception:
                pass


def nucleo_thread(p, a, stop):
    try:
        import serial
        ser = serial.Serial(a.nucleo_port, 230400, timeout=0.2)
        time.sleep(0.3); ser.reset_input_buffer()
        ser.write(b'I\n')
        n, t0, info = 0, time.monotonic(), ''
        while not stop.is_set():
            line = ser.readline().decode('ascii', 'replace').strip()
            if line.startswith('I,'):
                info = line
            if not line.startswith('T,'):
                continue
            f = line.split(',')[1:]
            if len(f) != len(FIELDS):
                continue
            d = dict(zip(FIELDS, (int(x) for x in f)))
            n += 1
            g1 = [d[k] / 8192 for k in ('ax1', 'ay1', 'az1')]
            g2 = [d[k] / 8192 for k in ('ax2', 'ay2', 'az2')]
            p.set(rate=n / max(1e-3, time.monotonic() - t0), encL=d['encL'], encR=d['encR'], flags=d['flags'],
                  imu1=None if d['flags'] & 4 else g1, imu2=None if d['flags'] & 8 else g2,
                  driver='ENABLED' if d['flags'] & 1 else 'off', info=info)
        ser.close()
    except Exception as e:
        p.fail(f'{type(e).__name__}: {e}')


def bar(v, full, width=20):
    k = max(0, min(width, int(round(width * v / full)))) if full else 0
    return '#' * k + '.' * (width - k)


def render(cam, lid, nuc, t0):
    out = []
    out.append('=' * 78)
    out.append(f' VIBRATION-AWARE AMR  |  live sensor dashboard  |  {time.strftime("%H:%M:%S")}  |  up {time.monotonic() - t0:5.0f} s')
    out.append('=' * 78)
    s, d, e = cam.snap()
    out.append(f' CAMERA + ArUco   [{s}]' + (f'  {d.get("fps", 0):4.1f} fps, {d.get("frames", 0)} frames' if s == 'OK' else ''))
    if s == 'OK':
        ms = d.get('markers', [])
        if not ms:
            out.append('   no marker in view')
        for mid, st, dist, brg in ms:
            out.append(f'   >> marker {mid:2d} ({st:9s})  distance {dist:5.2f} m  bearing {brg:+5.1f} deg  {bar(max(0, 2.5 - dist), 2.5)}')
    elif e:
        out.append('   ' + e[:74])
    out.append('-' * 78)
    s, d, e = lid.snap()
    out.append(f' RPLIDAR A1       [{s}]' + (f'  model {d.get("model")}, health {d.get("health")}' if s == 'OK' else ''))
    if s == 'OK' and 'scans' in d:
        out.append(f'   {d["scans"]} scans, {d["rate"]:.1f} scans/s, {d["points"]} points in the last scan')
        out.append(f'   nearest {d["near_mm"] / 1000:5.2f} m at {d["near_deg"]:5.1f} deg   farthest {d["far_mm"] / 1000:5.2f} m')
        ah = d.get('ahead_mm')
        out.append('   ahead (+/-15 deg): ' + (f'{ah / 1000:5.2f} m' if ah else 'no return'))
    elif e:
        out.append('   ' + e[:74])
    out.append('-' * 78)
    s, d, e = nuc.snap()
    out.append(f' NUCLEO-F401RE    [{s}]' + (f'  telemetry {d.get("rate", 0):5.1f} Hz, motor driver {d.get("driver")}' if s == 'OK' else ''))
    if s == 'OK':
        for name, key in (('chassis IMU', 'imu1'), ('payload IMU', 'imu2')):
            g = d.get(key)
            if g is None:
                out.append(f'   {name}: read failed')
            else:
                mag = math.sqrt(sum(x * x for x in g))
                out.append(f'   {name}: x {g[0]:+5.2f}  y {g[1]:+5.2f}  z {g[2]:+5.2f} g   |a| {mag:4.2f} g')
        out.append(f'   encoders: left {d.get("encL", 0):8d}   right {d.get("encR", 0):8d}   flags {d.get("flags", 0)}')
    elif e:
        out.append('   ' + e[:74])
    out.append('=' * 78)
    out.append(' Read-only: no motor commands are sent.  Ctrl+C to quit.')
    return '\n'.join(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--no-camera', action='store_true'); ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--no-nucleo', action='store_true')
    ap.add_argument('--marker-mm', type=float, default=100.0); ap.add_argument('--hfov', type=float, default=66.0)
    ap.add_argument('--width', type=int, default=1014); ap.add_argument('--height', type=int, default=760)
    ap.add_argument('--lidar-port', default='/dev/ttyUSB0'); ap.add_argument('--nucleo-port', default='/dev/ttyACM0')
    ap.add_argument('--log', help='optional CSV: one row per refresh')
    a = ap.parse_args()
    sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
    cam, lid, nuc = Panel('camera'), Panel('lidar'), Panel('nucleo')
    stop = threading.Event()
    for flag, panel, fn in ((a.no_camera, cam, camera_thread), (a.no_lidar, lid, lidar_thread), (a.no_nucleo, nuc, nucleo_thread)):
        if flag:
            panel.fail('disabled by option')
        else:
            threading.Thread(target=fn, args=(panel, a, stop), daemon=True).start()
    log = csv.writer(open(a.log, 'w', newline='')) if a.log else None
    if log:
        log.writerow(['time', 'markers', 'lidar_rate', 'lidar_nearest_m', 'nucleo_rate', 'imu1_g', 'imu2_g'])
    t0 = time.monotonic()
    try:
        while True:
            sys.stdout.write('\033[H\033[J' + render(cam, lid, nuc, t0) + '\n'); sys.stdout.flush()
            if log:
                _, c, _ = cam.snap(); _, l, _ = lid.snap(); _, n, _ = nuc.snap()
                log.writerow([time.strftime('%H:%M:%S'),
                              ';'.join(f'{m[0]}:{m[2]:.2f}m' for m in c.get('markers', [])),
                              round(l.get('rate', 0), 2), round(l.get('near_mm', 0) / 1000, 3),
                              round(n.get('rate', 0), 1), n.get('imu1'), n.get('imu2')])
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set(); time.sleep(0.5)
        print('\nStopped.')


if __name__ == '__main__':
    main()
