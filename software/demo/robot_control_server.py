#!/usr/bin/env python3
"""Robot control dashboard: run the demos from a browser on the laptop.

Runs on the Raspberry Pi 5. Start it, then open  http://amr-pi.local:8080  (or http://<Pi IP>:8080) on the laptop
while both are on the same Wi-Fi (for example the phone hotspot).

    cd ~/vibration-aware-amr/software/demo
    python3 robot_control_server.py                 # repo assumed at ~/vibration-aware-amr
    python3 robot_control_server.py --repo ~/vibration-aware-amr --port 8080

Safety
- One demo at a time (they share the Nucleo, LiDAR and camera).
- STOP kills the running demo (Ctrl+C first, so it sends S itself), then sends S to the Nucleo directly.
- Dead-man: the page sends a heartbeat every 0.5 s. If none arrives for 2.5 s (laptop asleep, Wi-Fi dropped,
  tab closed) the running demo is stopped. The Nucleo's own 0.5 s timeout and the motor switch remain the
  last lines of defence. Not a safety-rated system: keep the motor switch within reach.
Only Python's standard library is used. Anyone on the same network can open the page: use your own hotspot.
"""
import argparse, json, math, os, re, signal, subprocess, sys, threading, time
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

ANSI = re.compile(r'\x1b\[[0-9;?]*[A-Za-z]')
CLEAR = '\x1b[H\x1b[J'


DRIVE_FILE = '/tmp/amr_drive.json'


def demos(repo):
    s = os.path.join(repo, 'software')
    def mission(mode, p, extra=()):
        return (['mission.py', '--mode', mode, '--nucleo-port', p['nucleo'], '--drive-pwm', p['drive_pwm'],
                 '--turn-pwm', p['turn_pwm'], '--balance', p['balance'], '--front-m', p['front_m'],
                 '--width-m', p['width_m']] + list(extra))
    drive_p = dict(drive_pwm='900', turn_pwm='900', balance='10', front_m='0.20', width_m='0.26')
    return {
        'm_cal': dict(title='Calibrate (spins, drives 30 cm)', cwd=f'{s}/demo', drives=True, deadman=20,
                      cmd=lambda p: mission('calibrate', p), params=dict(drive_p)),
        'm_explore': dict(title='Explore & map (auto)', cwd=f'{s}/demo', drives=True, deadman=20, camera=True,
                          cmd=lambda p: mission('explore', p, ['--seconds', p['seconds'], '--guard-m', p['guard_m'], '--expect', p['expect']]
                                                + (['--resume'] if p['resume'] == 'yes' else []) + (['--adaptive'] if p['adaptive'] == 'yes' else [])),
                          params=dict(seconds='600', expect='4', resume='no', adaptive='no', guard_m='0.20', **drive_p)),
        'm_manual': dict(title='Map by hand (arrow keys)', cwd=f'{s}/demo', drives=True, camera=True,
                         cmd=lambda p: mission('map_manual', p, ['--seconds', p['seconds'], '--guard-m', p['guard_m']]
                                               + (['--resume'] if p['resume'] == 'yes' else [])),
                         params=dict(seconds='600', resume='no', guard_m='0.20', **drive_p)),
        'm_goto': dict(title='Go to markers', cwd=f'{s}/demo', drives=True, deadman=20,
                       cmd=lambda p: mission('goto', p, ['--targets', p['targets'], '--start', p['start'],
                                                         '--guard-m', p['guard_m'], '--dwell-s', p['dwell_s']] + (['--adaptive'] if p['adaptive'] == 'yes' else [])),
                       params=dict(targets='all', start='auto', adaptive='no', guard_m='0.20', dwell_s='4', **drive_p)),
        'vib_base': dict(title='Vibration baseline (straight passes)', cwd=f'{s}/demo', drives=True, deadman=20,
                         cmd=lambda p: mission('vibe', p, ['--surface', p['surface'], '--pwms', p['pwms'], '--passes', p['passes'],
                                                          '--shuttle-m', p['distance_m'], '--guard-m', p['guard_m']] + (['--adaptive'] if p['adaptive'] == 'yes' else [])),
                         params=dict(surface='flat', pwms='900', passes='3', distance_m='1.5', adaptive='no', guard_m='0.20', **drive_p)),
        'vib_set': dict(title='Set vibration thresholds from baselines', cwd=f'{s}/demo', drives=False,
                        cmd=lambda p: ['vib_thresholds.py', '--rough-label', p['rough']], params=dict(rough='cardboard')),
        'imu': dict(title='IMU check', cwd=f'{s}/vibration_trials', drives=False,
                    cmd=lambda p: ['imu_check.py', '--port', p['nucleo'], '--seconds', p['seconds']],
                    params=dict(seconds='15')),
        'logger': dict(title='Sensor logger (record all sensors, no motors)', cwd=f'{s}/demo', drives=False,
                       cmd=lambda p: ['sensor_logger.py', '--seconds', p['seconds'], '--lidar-offset', p['lidar_offset']]
                       + ([] if p['lidar'] == 'yes' else ['--no-lidar']) + (['--lidar-ccw'] if p['lidar_ccw'] == 'yes' else []),
                       params=dict(seconds='120', lidar='yes', lidar_offset='0', lidar_ccw='no')),
        'sensors': dict(title='Live sensor dashboard', cwd=f'{s}/aruco_stations', drives=False, camera=True,
                        cmd=lambda p: ['sensor_dashboard.py'] + ([] if p['lidar'] == 'yes' else ['--no-lidar']),
                        params=dict(lidar='yes')),
        'wander_dry': dict(title='Wander: dry run (no motors)', cwd=f'{s}/demo', drives=False,
                           cmd=lambda p: ['lidar_wander.py', '--dry-run', '--seconds', p['seconds'],
                                          '--lidar-offset', p['lidar_offset']] + (['--lidar-ccw'] if p['lidar_ccw'] == 'yes' else []),
                           params=dict(seconds='30', lidar_offset='0', lidar_ccw='no')),
        'wander_cal': dict(title='Wander: LiDAR direction check', cwd=f'{s}/demo', drives=False,
                           cmd=lambda p: ['lidar_wander.py', '--calibrate', '--lidar-offset', p['lidar_offset']]
                           + (['--lidar-ccw'] if p['lidar_ccw'] == 'yes' else []),
                           params=dict(lidar_offset='0', lidar_ccw='no')),
        'wander': dict(title='Wander: DRIVE (avoid obstacles)', cwd=f'{s}/demo', drives=True,
                       cmd=lambda p: ['lidar_wander.py', '--seconds', p['seconds'], '--fwd-pwm', p['fwd_pwm'],
                                      '--turn-pwm', p['turn_pwm'], '--stop-m', p['stop_m'], '--lidar-offset', p['lidar_offset']]
                       + (['--lidar-ccw'] if p['lidar_ccw'] == 'yes' else [])
                       + (['--invert-left'] if p['invert_left'] == 'yes' else [])
                       + (['--invert-right'] if p['invert_right'] == 'yes' else []),
                       params=dict(seconds='60', fwd_pwm='350', turn_pwm='380', stop_m='0.30', lidar_offset='0',
                                   lidar_ccw='no', invert_left='no', invert_right='no')),
        'manual': dict(title='Manual drive (arrow keys)', cwd=f'{s}/demo', drives=True,
                       cmd=lambda p: ['manual_drive.py', '--nucleo-port', p['nucleo'], '--max-pwm', p['max_pwm'], '--seconds', p['seconds'],
                                      '--guard-m', p['guard_m'], '--lidar-offset', p['lidar_offset'], '--balance', p['balance']]
                       + ([] if p['lidar'] == 'yes' else ['--no-lidar'])
                       + (['--lidar-ccw'] if p['lidar_ccw'] == 'yes' else [])
                       + (['--invert-left'] if p['invert_left'] == 'yes' else [])
                       + (['--invert-right'] if p['invert_right'] == 'yes' else []),
                       params=dict(max_pwm='900', balance='10', seconds='300', lidar='yes', guard_m='0.20', lidar_offset='0',
                                   lidar_ccw='no', invert_left='no', invert_right='no')),
        'trial': dict(title='Vibration trial: DRIVE', cwd=f'{s}/vibration_trials', drives=True,
                      cmd=lambda p: ['run_trial.py', '--port', p['nucleo'], '--mode', p['mode'], '--speed', p['speed'],
                                     '--distance', p['distance'], '--counts-per-rev', p['counts_per_rev'],
                                     '--drive', p['drive'], '--pwm-at-speed', p['pwm_at_speed'],
                                     '--deck', p['deck'], '--label', f"{p['surface']}_{p['run']}",
                                     '--notes', f"surface={p['surface']}", '--out', 'trial_runs']
                      + (['--lidar'] if p['lidar'] == 'yes' else []),
                      params=dict(mode='fixed', speed='0.10', distance='2.0', counts_per_rev='', drive='pwm',
                                  pwm_at_speed='400', deck='rigid', surface='plain', run='1', lidar='yes')),
        'analyse': dict(title='Analyse trials', cwd=f'{s}/vibration_trials', drives=False,
                        cmd=lambda p: ['analyse_trials.py', 'trial_runs', '--out', 'trial_results'], params={}),
        'map': dict(title='LiDAR map + IMUs (no motors)', cwd=f'{s}/demo', drives=False,
                    cmd=lambda p: ['lidar_map.py', '--seconds', p['seconds'], '--map-m', p['map_m'], '--nucleo-port', p['nucleo']],
                    params=dict(seconds='300', map_m='12')),
        'stations_dry': dict(title='ArUco stations: dry run (no motors)', cwd=f'{s}/aruco_stations', drives=False, camera=True,
                             cmd=lambda p: ['run_stations.py', '--picamera', '--mission'] + p['mission'].split()
                             + ['--seconds', p['seconds'], '--marker-mm', p['marker_mm'], '--save-frames'],
                             params=dict(mission='pickup dropoff recharge', seconds='60', marker_mm='100')),
    }


def mission_info():
    """Latest saved map + markers and the calibration, for the dashboard's Mission card."""
    out = dict(map=None, markers=[], calib=None, vib=None, baselines=[])
    try:
        out['vib'] = json.load(open(os.path.expanduser('~/amr_vibration.json')))
    except (OSError, ValueError):
        pass
    try:
        import glob
        for f in sorted(glob.glob(os.path.expanduser('~/amr_vibration/baselines/*.json')))[-6:]:
            d = json.load(open(f))
            if d.get('simulated'):
                continue
            out['baselines'].append(dict(name=os.path.basename(f)[:-5], surface=d.get('surface'), adaptive=d.get('adaptive'),
                                         by_pwm={k: (v['rms']['p95'] if v.get('rms') else None) for k, v in d.get('by_pwm', {}).items()}))
    except (OSError, ValueError, KeyError):
        pass
    try:
        out['calib'] = json.load(open(os.path.expanduser('~/amr_config.json')))
    except (OSError, ValueError):
        pass
    try:
        d = open(os.path.expanduser('~/amr_maps/latest.txt')).read().strip()
        meta = json.load(open(os.path.join(d, 'meta.json')))
        mk = json.load(open(os.path.join(d, 'markers.json')))
        out['map'] = dict(dir=d, name=os.path.basename(d), saved=meta.get('saved'), scans=meta.get('scans'))
        out['markers'] = sorted(mk.values(), key=lambda m: m['id'])
    except (OSError, ValueError):
        pass
    return out


def log_roots(repo):
    return [os.path.expanduser('~/amr_logs'), os.path.join(repo, 'software', 'vibration_trials', 'trial_runs'),
            os.path.join(repo, 'software', 'vibration_trials', 'trial_results')]


def list_logs(repo, limit=50):
    """Newest log folders (and trial files) first, with their files."""
    out = []
    for root in log_roots(repo):
        if not os.path.isdir(root):
            continue
        for name in os.listdir(root):
            p = os.path.join(root, name)
            if os.path.isdir(p):
                files = [os.path.join(p, f) for f in sorted(os.listdir(p)) if os.path.isfile(os.path.join(p, f))]
            else:
                files = [p]
            if files:
                out.append(dict(name=f'{os.path.basename(root)}/{name}', mtime=max(os.path.getmtime(f) for f in files),
                                files=[dict(path=f, name=os.path.basename(f), kb=round(os.path.getsize(f) / 1024, 1)) for f in files]))
    out.sort(key=lambda x: -x['mtime'])
    return out[:limit]


class CameraFeed:
    """Live JPEG feed from the AI Camera with ArUco markers drawn on. Runs in this server, one camera user at a time."""

    def __init__(self, repo, marker_mm=100.0, hfov=66.0):
        self.repo, self.marker_mm, self.hfov = repo, marker_mm, hfov
        self.lock, self.jpeg, self.err, self.info, self.dets = threading.Lock(), None, '', '', []
        self.thread, self.stop_flag = None, threading.Event()

    def running(self):
        return self.thread is not None and self.thread.is_alive()

    def start(self):
        if self.running():
            return
        self.stop_flag.clear(); self.err = ''
        self.thread = threading.Thread(target=self._run, daemon=True); self.thread.start()

    def stop(self, wait=3.0):
        self.stop_flag.set()
        if self.thread is not None:
            self.thread.join(timeout=wait)
        with self.lock:
            self.jpeg = None

    def _run(self):
        cam = None
        try:
            import cv2
            sys.path.insert(0, os.path.join(self.repo, 'software', 'aruco_stations'))
            import stations as S
            from picamera2 import Picamera2
            W, H = 1014, 760
            cam = Picamera2()
            cam.configure(cam.create_video_configuration(main={'size': (W, H), 'format': 'RGB888'}))
            cam.start(); time.sleep(0.8)
            det = S.Detector(S.Camera.approximate(W, H, self.hfov), self.marker_mm / 1000.0)
            n, t0 = 0, time.monotonic()
            while not self.stop_flag.is_set():
                bgr = cam.capture_array('main')
                gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
                dets = det.detect(gray)
                img = bgr.copy()
                for d in dets:
                    c = getattr(d, 'corners', None)
                    if c is not None:
                        import numpy as np
                        pts = np.asarray(c, dtype=np.int32).reshape(-1, 2)
                        cv2.polylines(img, [pts], True, (0, 220, 0), 4)
                        x, y = int(pts[:, 0].min()), int(pts[:, 1].min()) - 12
                    else:
                        x, y = 20, 60
                    label = f'{d.station} (id {d.marker_id})  {d.distance_m:.2f} m  {math.degrees(d.bearing_rad):+.0f} deg'
                    cv2.putText(img, label, (x, max(30, y)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 0), 5, cv2.LINE_AA)
                    cv2.putText(img, label, (x, max(30, y)), cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 255, 0), 2, cv2.LINE_AA)
                n += 1
                fps = n / max(1e-3, time.monotonic() - t0)
                cv2.putText(img, f'{fps:4.1f} fps  markers: {len(dets)}', (12, H - 16), cv2.FONT_HERSHEY_SIMPLEX, 0.7,
                            (255, 255, 255), 2, cv2.LINE_AA)
                small = cv2.resize(img, (640, 480))
                ok, buf = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 70])
                if ok:
                    with self.lock:
                        self.jpeg = buf.tobytes()
                        self.info = ', '.join(f'{d.station} {d.distance_m:.2f} m' for d in dets) or 'no markers'
                        self.dets = [dict(station=d.station, id=int(d.marker_id), dist_m=round(d.distance_m, 3),
                                          bearing_deg=round(math.degrees(d.bearing_rad), 1),
                                          angle_deg=round(math.degrees(d.yaw_rad), 1)) for d in dets]
        except Exception as e:
            self.err = f'{type(e).__name__}: {e}'
        finally:
            if cam is not None:
                try:
                    cam.stop(); cam.close()
                except Exception:
                    pass

    def frame(self):
        with self.lock:
            return self.jpeg


class Runner:
    def __init__(self, repo, nucleo, camera=None):
        self.repo, self.nucleo, self.camera = repo, nucleo, camera
        self.lock = threading.Lock()
        self.proc, self.name, self.t0, self.exit = None, None, None, None
        self.out, self.screen = deque(maxlen=600), []
        self.last_beat = time.monotonic()
        self.uses_camera = False

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self, key, params):
        D = demos(self.repo)
        if key not in D:
            return False, f'unknown demo {key}'
        with self.lock:
            if self.running():
                return False, f'{self.name} is still running: press STOP first'
            d = D[key]
            p = dict(d['params']); p.update({k: str(v).strip() for k, v in (params or {}).items()})
            p['nucleo'] = self.nucleo
            self.deadman = float(d.get('deadman', self.default_deadman))
            if key == 'trial' and not p.get('counts_per_rev'):
                return False, 'enter counts per wheel turn first (measure it once with the wheel mark test)'
            if d.get('camera') and self.camera is not None and self.camera.running():
                self.out.append('[camera feed paused: this demo needs the camera]')
                self.camera.stop()
            args = [sys.executable, '-u'] + d['cmd'](p)
            if not os.path.isdir(d['cwd']):
                return False, f'folder not found: {d["cwd"]} (is the repo at {self.repo}?)'
            self.out.clear(); self.screen = []
            self.out.append('$ ' + ' '.join(args[2:]))
            self.proc = subprocess.Popen(args, cwd=d['cwd'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                         stdin=subprocess.DEVNULL, bufsize=0, start_new_session=True,
                                         preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
            self.name, self.key, self.t0, self.exit = d['title'], key, time.monotonic(), None
            self.uses_camera = bool(d.get('camera'))
            self.last_beat = time.monotonic()
            threading.Thread(target=self._read, args=(self.proc,), daemon=True).start()
            return True, 'started'

    def _read(self, proc):
        buf = ''
        while True:
            chunk = proc.stdout.read(1024)
            if not chunk:
                break
            buf += chunk.decode('utf-8', 'replace')
            if CLEAR in buf:                                   # full-screen redraws (sensor dashboard)
                buf = buf.split(CLEAR)[-1]
                self.screen = ANSI.sub('', buf).splitlines()
                continue
            *lines, buf = buf.replace('\r', '\n').split('\n')
            for ln in lines:
                self.out.append(ANSI.sub('', ln))
        if buf.strip() and CLEAR not in buf:
            self.out.append(ANSI.sub('', buf))
        self.exit = proc.wait()
        self.out.append(f'[finished, exit code {self.exit}]')

    def stop(self, reason='STOP pressed'):
        try:
            os.remove(DRIVE_FILE)                              # no held keys survive a stop
        except OSError:
            pass
        with self.lock:
            p = self.proc
            if p is not None and p.poll() is None:
                self.out.append(f'[{reason}: stopping]')
                for sig, wait in ((signal.SIGINT, 3.0), (signal.SIGTERM, 2.0), (signal.SIGKILL, 1.0)):
                    try:
                        os.killpg(p.pid, sig)
                    except ProcessLookupError:
                        break
                    try:
                        p.wait(timeout=wait); break
                    except subprocess.TimeoutExpired:
                        continue
        self.send_s()

    def send_s(self):
        try:
            import serial
            with serial.Serial(self.nucleo, 230400, timeout=0.2) as s:
                s.write(b'S\n'); s.write(b'S\n')
            self.out.append('[S sent to the Nucleo]')
        except Exception as e:
            self.out.append(f'[could not send S directly: {e}; the 0.5 s firmware timeout still applies]')

    def watchdog(self, timeout):
        self.default_deadman = self.deadman = timeout
        while True:
            time.sleep(0.25)
            if self.running() and time.monotonic() - self.last_beat > self.deadman:
                self.stop(f'no heartbeat from the laptop for {self.deadman:.0f} s')

    def mission_cam(self):
        """Camera frames written by mission.py while it owns the camera (fresh = under 2 s old)."""
        try:
            if time.time() - os.stat('/tmp/amr_cam.jpg').st_mtime < 2.0:
                try:
                    dets = json.load(open('/tmp/amr_cam.json')).get('dets', [])
                except (OSError, ValueError):
                    dets = []
                return dets
        except OSError:
            pass
        return None

    def status(self):
        cam = self.camera
        mc = None if (cam and cam.running()) else self.mission_cam()
        live = None
        try:
            st = os.stat('/tmp/amr_live.json')
            if time.time() - st.st_mtime < 3.0:
                with open('/tmp/amr_live.json') as fh:
                    live = json.load(fh)
        except (OSError, ValueError):
            pass
        return dict(running=self.running(), name=self.name, key=getattr(self, 'key', None), exit=self.exit, live=live,
                    camera=dict(on=bool(cam and cam.running()) or mc is not None, src='mission' if mc is not None else 'feed',
                                err=cam.err if cam and mc is None else '',
                                info=(', '.join(f"{d['station']} {d['dist_m']:.2f} m" for d in mc) or 'no markers') if mc is not None else (cam.info if cam else ''),
                                dets=mc if mc is not None else (cam.dets if cam and cam.running() else [])),
                    seconds=round(time.monotonic() - self.t0, 1) if self.t0 else 0,
                    output=list(self.out)[-200:], screen=self.screen)


PAGE = r"""<!doctype html><html lang="en"><head><meta charset="utf-8"><title>AMR Control</title>
<meta name="viewport" content="width=device-width,initial-scale=1">
<style>
:root{--bg:#0b0f17;--panel:#121826;--panel2:#171f30;--line:#232c40;--text:#e6ebf5;--mute:#8a94a8;--dim:#5b6479;
--acc:#4f8cff;--acc2:#7c5cff;--ok:#2fd27f;--warn:#ffb020;--bad:#ff4d5e;--drive:#ff8a3d;--r:14px}
*{box-sizing:border-box}html,body{margin:0;background:var(--bg);color:var(--text);
font:14px/1.45 Inter,system-ui,-apple-system,"Segoe UI",Roboto,Arial,sans-serif;-webkit-font-smoothing:antialiased}
.top{position:sticky;top:0;z-index:5;display:flex;align-items:center;gap:14px;padding:14px 22px;
background:rgba(11,15,23,.82);backdrop-filter:blur(10px);border-bottom:1px solid var(--line)}
.brand{display:flex;align-items:center;gap:10px;font-weight:700;letter-spacing:.2px;font-size:16px}
.logo{width:30px;height:30px;border-radius:9px;background:linear-gradient(135deg,var(--acc),var(--acc2));display:grid;place-items:center;font-size:15px}
.sub{color:var(--mute);font-weight:500;font-size:13px}
.sp{flex:1}
.pill{display:inline-flex;align-items:center;gap:7px;padding:6px 12px;border-radius:999px;background:var(--panel2);border:1px solid var(--line);font-size:12.5px;color:var(--mute)}
.dot{width:8px;height:8px;border-radius:50%;background:var(--dim)}.dot.ok{background:var(--ok);box-shadow:0 0 10px var(--ok)}
.dot.bad{background:var(--bad);box-shadow:0 0 10px var(--bad)}.dot.run{background:var(--warn);box-shadow:0 0 10px var(--warn);animation:pulse 1.2s infinite}
@keyframes pulse{50%{opacity:.35}}
#stop{border:0;border-radius:12px;padding:12px 30px;font:800 17px/1 Inter,system-ui,sans-serif;letter-spacing:1.5px;color:#fff;cursor:pointer;
background:linear-gradient(180deg,#ff5a68,#e3263a);box-shadow:0 6px 22px rgba(255,77,94,.35),inset 0 1px 0 rgba(255,255,255,.25)}
#stop:active{transform:translateY(1px)}
.wrap{display:grid;grid-template-columns:380px 1fr;gap:18px;padding:18px 22px 40px;max-width:1700px;margin:0 auto}
@media(max-width:1100px){.wrap{grid-template-columns:1fr}}
.mk{display:grid;gap:8px;margin-top:10px}.mki{display:flex;align-items:center;gap:12px;padding:8px 10px;border:1px solid var(--line);border-radius:10px;background:var(--panel2)}
.mkid{width:28px;height:28px;border-radius:8px;display:grid;place-items:center;font-weight:700;background:rgba(47,210,127,.15);color:var(--ok)}
.go.mini{width:auto;padding:7px 16px;margin:0;font-size:13px}.go.all{width:100%;margin-top:2px}
.group{margin-bottom:18px}.gh{font-size:11.5px;font-weight:700;letter-spacing:1.3px;text-transform:uppercase;color:var(--dim);margin:4px 4px 10px}
.card{background:var(--panel);border:1px solid var(--line);border-radius:var(--r);padding:14px 16px;margin-bottom:10px}
.demo{transition:border-color .15s}.demo:hover{border-color:#34405c}
.demo .hd{display:flex;align-items:center;gap:8px;cursor:pointer}.demo .t{font-weight:600;flex:1}
.badge{font-size:10.5px;font-weight:700;letter-spacing:.6px;padding:3px 8px;border-radius:999px;text-transform:uppercase}
.b-drive{background:rgba(255,138,61,.14);color:var(--drive);border:1px solid rgba(255,138,61,.35)}
.b-safe{background:rgba(47,210,127,.1);color:var(--ok);border:1px solid rgba(47,210,127,.25)}
.chev{color:var(--dim);transition:transform .2s;font-size:12px}.demo.open .chev{transform:rotate(90deg)}
.params{display:none;grid-template-columns:repeat(3,1fr);gap:8px 10px;margin-top:12px}.demo.open .params{display:grid}
.f label{display:block;font-size:11px;color:var(--mute);margin-bottom:3px}
.f input,.f select{width:100%;background:var(--bg);border:1px solid var(--line);color:var(--text);border-radius:8px;padding:6px 8px;font:13px Inter,system-ui,sans-serif;outline:none}
.f input:focus,.f select:focus{border-color:var(--acc)}
.go{margin-top:12px;width:100%;border:0;border-radius:10px;padding:9px 12px;font-weight:600;color:#fff;cursor:pointer;background:linear-gradient(180deg,#5b95ff,#3f76ec)}
.drive .go{background:linear-gradient(180deg,#ff9a55,#f07224)}.go:hover{filter:brightness(1.08)}
.demo .go.quick{display:none}.demo.open .go{display:block}
.row{display:grid;gap:18px}.r2{grid-template-columns:1.25fr 1fr}@media(max-width:1300px){.r2{grid-template-columns:1fr}}
.ph{display:flex;align-items:center;gap:10px;margin-bottom:12px}.ph h2{margin:0;font-size:15px;font-weight:650}.ph .sp{flex:1}
.seg{display:inline-flex;background:var(--bg);border:1px solid var(--line);border-radius:10px;padding:3px}
.seg button{border:0;background:transparent;color:var(--mute);padding:6px 14px;border-radius:7px;font-weight:600;cursor:pointer}
.seg button.on{background:var(--acc);color:#fff}
.cam{position:relative;aspect-ratio:4/3;border-radius:12px;overflow:hidden;background:radial-gradient(ellipse at center,#141b2b,#0b0f17);border:1px solid var(--line);display:grid;place-items:center}
.cam img{width:100%;height:100%;object-fit:contain;display:none}.cam .ph2{color:var(--dim);font-size:13px;text-align:center}
.cam .ov{position:absolute;left:10px;bottom:10px;display:flex;gap:6px;flex-wrap:wrap}
.chip{background:rgba(11,15,23,.75);border:1px solid var(--line);padding:4px 9px;border-radius:999px;font-size:12px}
.chip.g{border-color:rgba(47,210,127,.5);color:#bff5d9}
.tiles{display:grid;grid-template-columns:repeat(2,1fr);gap:10px}
.tile{background:var(--panel2);border:1px solid var(--line);border-radius:12px;padding:12px}
.tile .k{font-size:11px;color:var(--mute);text-transform:uppercase;letter-spacing:.8px;font-weight:600}
.tile .v{font-size:22px;font-weight:700;margin-top:4px;font-variant-numeric:tabular-nums}.tile .u{font-size:12px;color:var(--mute);font-weight:500;margin-left:3px}
.tile .s{font-size:12px;color:var(--mute);margin-top:2px;font-variant-numeric:tabular-nums}
.axes{margin-top:8px;display:grid;gap:5px}.ax{display:grid;grid-template-columns:14px 1fr 56px;align-items:center;gap:8px;font-size:12px;color:var(--mute)}
.bar{position:relative;height:6px;background:#0d1320;border-radius:99px;overflow:hidden}.bar i{position:absolute;top:0;bottom:0;border-radius:99px;background:linear-gradient(90deg,var(--acc),var(--acc2))}
.bar:after{content:"";position:absolute;left:50%;top:-2px;bottom:-2px;width:1px;background:#33405a}
.ax b{color:var(--text);font-weight:600;text-align:right;font-variant-numeric:tabular-nums}
.gauge{position:relative;height:10px;border-radius:99px;margin-top:10px;background:linear-gradient(90deg,#1e3a2c 0 20%,#3a3418 20% 35%,#3d2418 35% 100%)}
.gauge .needle{position:absolute;top:-4px;width:3px;height:18px;border-radius:2px;background:#fff;box-shadow:0 0 8px #fff;transition:left .25s}
.gl{display:flex;justify-content:space-between;font-size:10.5px;color:var(--dim);margin-top:4px}
canvas{width:100%;display:block}
.radarbox{background:var(--panel2);border:1px solid var(--line);border-radius:12px;padding:10px}
pre{margin:0;background:#070a10;border:1px solid var(--line);border-radius:12px;padding:12px 14px;height:300px;overflow:auto;
font:12.5px/1.5 "JetBrains Mono",ui-monospace,Consolas,monospace;color:#c9f7d8;white-space:pre-wrap}
.state{display:flex;align-items:center;gap:8px;font-size:13px;color:var(--mute)}.state b{color:var(--text)}
.logs{display:grid;gap:8px;max-height:320px;overflow:auto}.lg{background:var(--panel2);border:1px solid var(--line);border-radius:10px;padding:9px 11px}
.lg .n{font-weight:600;font-size:13px}.lg .d{font-size:11.5px;color:var(--dim)}
.lg a{display:inline-block;margin:6px 8px 0 0;font-size:12px;color:#9fc0ff;text-decoration:none;background:#0f1626;border:1px solid var(--line);padding:3px 8px;border-radius:7px}
.lg a:hover{border-color:var(--acc)}
.ghost{border:1px solid var(--line);background:var(--panel2);color:var(--mute);border-radius:8px;padding:5px 11px;cursor:pointer;font-weight:600;font-size:12px}
.ghost:hover{color:var(--text)}
.pad{display:none;align-items:center;gap:26px;flex-wrap:wrap;border-color:rgba(255,138,61,.45);box-shadow:0 0 0 1px rgba(255,138,61,.15),0 10px 30px rgba(255,138,61,.08)}
.pad.show{display:flex}.keys{display:grid;grid-template-columns:repeat(3,58px);grid-template-rows:repeat(2,58px);gap:8px}
.key{display:grid;place-items:center;border-radius:12px;background:var(--panel2);border:1px solid var(--line);border-bottom-width:3px;
font-size:22px;color:var(--mute);cursor:pointer;user-select:none;touch-action:none;transition:all .08s}
.key.on{background:linear-gradient(180deg,#ff9a55,#f07224);color:#fff;border-color:#f07224;transform:translateY(2px);border-bottom-width:1px}
.key.up{grid-column:2}.key.left{grid-column:1;grid-row:2}.key.down{grid-column:2;grid-row:2}.key.right{grid-column:3;grid-row:2}
.padinfo{flex:1;min-width:240px}.padinfo h2{margin:0 0 4px;font-size:15px}.big{font-size:26px;font-weight:800;letter-spacing:1px}
input[type=range]{width:100%;accent-color:var(--drive)}
.runchips{display:flex;gap:6px;flex-wrap:wrap;margin:-4px 0 10px}
.mapbox{background:#0b0f17;border:1px solid var(--line);border-radius:12px;display:grid;place-items:center;min-height:280px;overflow:hidden}
.mapbox img{max-width:100%;max-height:620px;display:block}
.lock{display:grid;gap:8px;margin-top:12px}
.lk{background:var(--panel2);border:1px solid rgba(47,210,127,.4);border-radius:12px;padding:10px 12px;display:grid;gap:6px}
.lk .nm{font-weight:700;font-size:15px;color:var(--ok)}.lk .nums{display:flex;flex-wrap:wrap;gap:6px 18px;font-size:12px;color:var(--mute)}
.lk .nums b{font-size:17px;color:var(--text);margin-right:3px;font-variant-numeric:tabular-nums}
.brg{position:relative;height:6px;border-radius:99px;background:#0d1320}.brg i{position:absolute;top:-3px;width:3px;height:12px;border-radius:2px;background:var(--ok)}
.brg:after{content:"";position:absolute;left:50%;top:-3px;width:1px;height:12px;background:#33405a}
.kbd{font:11px ui-monospace,monospace;border:1px solid var(--line);border-bottom-width:2px;border-radius:5px;padding:1px 5px;color:var(--mute)}
</style></head><body>
<div class="top">
  <div class="brand"><div class="logo">&#9881;</div><div>Vibration-Aware AMR<div class="sub">Demo control</div></div></div>
  <div class="sp"></div>
  <span class="pill" id="runpill"><span class="dot" id="rundot"></span><span id="runtxt">Idle</span></span>
  <span class="pill"><span class="dot" id="conndot"></span><span id="conn">Connecting</span></span>
  <span class="pill" title="Space (not in manual drive) or Esc also stops"><span class="kbd">Esc</span> stop</span>
  <button id="stop" onclick="stopAll()">STOP</button>
</div>
<div class="wrap">
  <aside id="demos"></aside>
  <section class="row">
    <div class="card pad" id="pad">
      <div class="keys">
        <div class="key up" data-k="up">&#9650;</div><div class="key left" data-k="left">&#9664;</div>
        <div class="key down" data-k="down">&#9660;</div><div class="key right" data-k="right">&#9654;</div>
      </div>
      <div class="padinfo"><h2 id="padtitle">Manual drive</h2>
        <div class="big" id="padstate">IDLE</div>
        <div class="sub" id="padcmd">Hold the arrow keys (or W A S D). Let go to stop. <span class="kbd">Esc</span> or STOP ends the demo.</div>
      </div>
      <div style="width:240px"><div class="sub" style="margin-bottom:6px">Speed <b id="spdv" style="color:var(--text)">50%</b> of max PWM</div>
        <input type="range" id="spd" min="20" max="100" step="10" value="50" oninput="$('spdv').textContent=this.value+'%'"></div>
    </div>
    <div class="card" id="missioncard">
      <div class="ph"><h2>Mission</h2><span class="sub" id="calinfo">calibration: -</span><div class="sp"></div><button class="ghost" onclick="mission()">Refresh</button></div>
      <div class="sub" id="mapsaved">No saved map yet. 1) Calibrate  2) Explore &amp; map (or Map by hand)  3) Go to markers.</div>
      <div class="mk" id="mklist"></div>
      <div class="sub" id="vibinfo" style="margin-top:12px"></div>
    </div>
    <div class="card" id="mappanel" style="display:none">
      <div class="ph"><h2>LiDAR map</h2><span class="sub" id="mapinfo"></span><div class="sp"></div><a class="ghost" href="/map.png" download="amr_map.png" style="text-decoration:none">Save PNG</a></div>
      <div class="mapbox"><img id="mapimg" alt="map"></div>
      <div class="sub" id="mapphase" style="margin-top:8px"></div>
      <div class="sub" style="margin-top:4px">Blue line = path, cyan = planned route, green dots = markers (ring = where the robot stops). STOP saves the map and markers.</div>
    </div>
    <div class="row r2">
      <div class="card">
        <div class="ph"><h2>Camera</h2><span class="sub" id="caminfo">off</span><div class="sp"></div>
          <div class="seg"><button id="camonbtn" onclick="cam(true)">On</button><button id="camoffbtn" class="on" onclick="cam(false)">Off</button></div></div>
        <div class="cam"><img id="camimg" alt="camera"><div class="ph2" id="camph">Camera is off<br><span style="font-size:12px">Turn it on to see the live feed with ArUco markers</span></div>
          <div class="ov" id="camchips"></div></div>
        <div class="lock" id="lock"></div>
      </div>
      <div class="card">
        <div class="ph"><h2>Live data</h2><span class="sub" id="livesrc">waiting for a live run</span></div>
        <div class="runchips" id="runchips"></div>
        <div class="tiles">
          <div class="tile"><div class="k">Nucleo telemetry</div><div class="v"><span id="hz">-</span><span class="u">Hz</span></div><div class="s" id="drv">driver -</div></div>
          <div class="tile"><div class="k">Payload vibration (0.5 s RMS)</div><div class="v"><span id="rms">-</span><span class="u">m/s²</span></div>
            <div class="gauge"><div class="needle" id="needle" style="left:0"></div></div><div class="gl"><span>0</span><span>0.20</span><span>0.35</span><span>1.0+</span></div></div>
          <div class="tile"><div class="k">Chassis IMU</div><div class="axes" id="imu1"></div></div>
          <div class="tile"><div class="k">Payload IMU</div><div class="axes" id="imu2"></div></div>
          <div class="tile"><div class="k">Encoders</div><div class="v" style="font-size:18px"><span id="encL">-</span> <span class="u">L</span> &nbsp; <span id="encR">-</span> <span class="u">R</span></div><div class="s" id="pwm">PWM -</div></div>
          <div class="tile"><div class="k">LiDAR</div><div class="v"><span id="near">-</span><span class="u">m nearest</span></div><div class="s" id="lid">-</div></div>
        </div>
      </div>
    </div>
    <div class="row r2" id="chartsrow" style="display:none">
      <div class="card"><div class="ph"><h2>Vibration history</h2><span class="sub">payload RMS, last 60 s</span></div>
        <canvas id="hist" height="150"></canvas></div>
      <div class="card"><div class="ph"><h2>LiDAR view</h2><span class="sub">top-down, forward is up</span></div>
        <div class="radarbox"><canvas id="radar" height="230"></canvas></div></div>
    </div>
    <div class="card">
      <div class="ph" style="margin-bottom:0"><h2>Console</h2><div class="state" id="state">Idle</div><div class="sp"></div><span class="sub" id="evt"></span><button class="ghost" id="outbtn" onclick="toggleOut()">Show output</button></div>
      <pre id="out" style="display:none;margin-top:12px"></pre>
    </div>
    <div class="card">
      <div class="ph"><h2>Recordings</h2><span class="sub">~/amr_logs and trial runs</span><div class="sp"></div><button class="ghost" onclick="logs()">Refresh</button></div>
      <div class="logs" id="logs"></div>
    </div>
  </section>
</div>
<script>
const MAIN=[['Mission',['m_cal','m_explore','m_manual','m_goto']],['Vibration',['vib_base','vib_set']],['Drive',['manual']]];
const ESSENTIAL=MAIN.flatMap(g=>g[1]);
let showAll=false;try{showAll=localStorage.getItem('amr_all')==='1';}catch(e){}
function toggleAll(){showAll=!showAll;try{localStorage.setItem('amr_all',showAll?'1':'0');}catch(e){}load();}
const GROUPS=[['Sensors',['imu','logger','sensors']],['Motion',['manual','wander_cal','wander_dry','wander']],['Vibration trials',['trial','analyse']],['Mapping',['map']],['Docking',['stations_dry']]];
const SELECTS={mode:['fixed','adaptive'],drive:['pwm','vel'],deck:['rigid','isolated','shelf_rigid'],surface:['plain','uneven'],
 lidar:['yes','no'],start:['auto','mapstart'],resume:['no','yes'],adaptive:['no','yes'],surface:['flat','cardboard','carpet','tiles'],rough:['cardboard','carpet','tiles'],lidar_ccw:['no','yes'],invert_left:['no','yes'],invert_right:['no','yes']};
const LABEL=p=>p.replace(/_/g,' ');
async function api(path,body){const r=await fetch(path,{method:body?'POST':'GET',headers:{'Content-Type':'application/json'},body:body?JSON.stringify(body):undefined});return r.json();}
let DEMOS={};
async function load(){DEMOS=await api('/demos');const box=document.getElementById('demos');box.innerHTML='';
 const rest=GROUPS.map(([g,ks])=>[g,ks.filter(k=>!ESSENTIAL.includes(k))]).filter(([g,ks])=>ks.length);
 const extra=Object.keys(DEMOS).filter(k=>!ESSENTIAL.includes(k)&&!GROUPS.some(g=>g[1].includes(k)));if(extra.length)rest.push(['Other',extra]);
 const groups=showAll?MAIN.concat(rest.map(([g,ks])=>['More · '+g,ks])):MAIN;
 for(const [g,keys] of groups){const ks=keys.filter(k=>DEMOS[k]);if(!ks.length)continue;
  const gd=document.createElement('div');gd.className='group';gd.innerHTML=`<div class="gh">${g}</div>`;
  for(const k of ks){const v=DEMOS[k];const c=document.createElement('div');c.className='card demo'+(v.drives?' drive':'');c.dataset.key=k;
   let h=`<div class="hd" onclick="this.parentNode.classList.toggle('open')"><span class="t">${v.title.replace(/:? ?\(.*\)$/,'').replace(': DRIVE','')}</span>`+
     `<span class="badge ${v.drives?'b-drive':'b-safe'}">${v.drives?'moves robot':'no motors'}</span><span class="chev">&#9654;</span></div><div class="params">`;
   for(const [p,def] of Object.entries(v.params)){
    h+=`<div class="f"><label>${LABEL(p)}</label>`+(SELECTS[p]?`<select id="${k}-${p}">`+SELECTS[p].map(o=>`<option ${o==def?'selected':''}>${o}</option>`).join('')+`</select>`:
       `<input id="${k}-${p}" value="${def}">`)+`</div>`;}
   h+=`</div><button class="go" onclick="go('${k}')">${v.drives?'Start (moves the robot)':'Start'}</button>`;
   c.innerHTML=h;if(!Object.keys(v.params).length)c.classList.add('open');gd.appendChild(c);}
  box.appendChild(gd);}
 const more=Object.keys(DEMOS).length-ESSENTIAL.filter(k=>DEMOS[k]).length;
 const b=document.createElement('button');b.className='ghost';b.style.width='100%';b.style.padding='10px';
 b.textContent=showAll?'▴ Hide older demos & sensor tools':`▾ Older demos & sensor tools (${more})`;b.onclick=toggleAll;box.appendChild(b);}
async function go(k){const v=DEMOS[k];const ps={};for(const p of Object.keys(v.params))ps[p]=document.getElementById(k+'-'+p).value;
 if(v.drives&&!confirm('This MOVES the robot.\n\nArea clear, wheels ready, motor switch within reach?'))return;
 const r=await api('/start',{demo:k,params:ps});if(!r.ok)alert(r.msg);}
async function stopAll(){await api('/stop',{});}
async function cam(on){const r=await api(on?'/camera/on':'/camera/off',{});if(r&&r.ok===false)alert(r.msg);}
const $=id=>document.getElementById(id);
function axes(el,g){if(!g){el.innerHTML='<div class="s" style="color:var(--bad)">read failed</div>';return;}
 el.innerHTML=['x','y','z'].map((a,i)=>{const v=g[i],w=Math.min(50,Math.abs(v)/1.5*50);const l=v>=0?50:50-w;
  return `<div class="ax"><span>${a}</span><div class="bar"><i style="left:${l}%;width:${w}%"></i></div><b>${(v>=0?'+':'')+v.toFixed(2)} g</b></div>`}).join('');}
const hist=[];
function drawHist(){const c=$('hist'),W=c.width=c.clientWidth*devicePixelRatio,H=c.height=150*devicePixelRatio,x=c.getContext('2d');x.scale(devicePixelRatio,devicePixelRatio);
 const w=W/devicePixelRatio,h=150,max=1.2,now=Date.now()/1000;x.clearRect(0,0,w,h);
 [[0.20,'#2fd27f'],[0.35,'#ffb020'],[1.0,'#ff4d5e']].forEach(([v,col])=>{const y=h-8-(v/max)*(h-16);x.strokeStyle=col+'55';x.setLineDash([4,4]);x.beginPath();x.moveTo(0,y);x.lineTo(w,y);x.stroke();
  x.setLineDash([]);x.fillStyle=col+'aa';x.font='10px Inter,system-ui';x.fillText(v.toFixed(2),4,y-3);});
 const pts=hist.filter(p=>now-p[0]<=60);if(pts.length<2)return;
 const g=x.createLinearGradient(0,0,0,h);g.addColorStop(0,'rgba(79,140,255,.45)');g.addColorStop(1,'rgba(79,140,255,0)');
 x.beginPath();pts.forEach((p,i)=>{const X=w-(now-p[0])/60*w,Y=h-8-Math.min(p[1],max)/max*(h-16);i?x.lineTo(X,Y):x.moveTo(X,Y)});
 const last=pts[pts.length-1];x.lineTo(w-(now-last[0])/60*w,h);x.lineTo(w-(now-pts[0][0])/60*w,h);x.closePath();x.fillStyle=g;x.fill();
 x.beginPath();pts.forEach((p,i)=>{const X=w-(now-p[0])/60*w,Y=h-8-Math.min(p[1],max)/max*(h-16);i?x.lineTo(X,Y):x.moveTo(X,Y)});x.strokeStyle='#6ea2ff';x.lineWidth=2;x.stroke();}
function drawRadar(l){const c=$('radar'),dpr=devicePixelRatio,w=c.clientWidth,h=230;c.width=w*dpr;c.height=h*dpr;const x=c.getContext('2d');x.scale(dpr,dpr);
 const cx=w/2,cy=h/2,R=Math.min(w,h)/2-8,range=2.5;x.clearRect(0,0,w,h);
 for(let i=1;i<=5;i++){x.beginPath();x.arc(cx,cy,R*i/5,0,7);x.strokeStyle=i==5?'#2a3550':'#1c2538';x.stroke();}
 x.fillStyle='#5b6479';x.font='10px Inter,system-ui';x.fillText('0.5 m',cx+R/5+3,cy-3);x.fillText('2.5 m',cx+R-30,cy-3);
 x.strokeStyle='#1c2538';x.beginPath();x.moveTo(cx,cy-R);x.lineTo(cx,cy+R);x.moveTo(cx-R,cy);x.lineTo(cx+R,cy);x.stroke();
 x.fillStyle='rgba(255,77,94,.12)';x.beginPath();x.moveTo(cx,cy);x.arc(cx,cy,R*0.30/range,-Math.PI/2-0.52,-Math.PI/2+0.52);x.closePath();x.fill();
 if(l&&l.pts){for(const [a,r] of l.pts){if(r>range)continue;const t=(a)*Math.PI/180,px=cx-Math.sin(t)*r/range*R,py=cy-Math.cos(t)*r/range*R;
   x.fillStyle=r<0.3?'#ff4d5e':'#4f8cff';x.fillRect(px-1.5,py-1.5,3,3);}}
 x.fillStyle='#e6ebf5';x.beginPath();x.moveTo(cx,cy-9);x.lineTo(cx-6,cy+6);x.lineTo(cx+6,cy+6);x.closePath();x.fill();}
function renderLive(L,camInfo){const n=(L&&L.nucleo)||{},l=(L&&L.lidar)||{};
 $('chartsrow').style.display=L?'grid':'none';
 $('livesrc').textContent=L?`${L.name} · ${L.seconds} s · ${L.log_dir.split('/').pop()}`:'waiting for a live run';
 const CH=[['state',v=>v],['phase',v=>v],['dist_m',v=>v.toFixed(2)+' m'],['cmd_m_s',v=>v.toFixed(3)+' m/s'],['speed_scale',v=>'scale '+v.toFixed(2)],
  ['front_m',v=>'front '+v.toFixed(2)+' m'],['speed_pct',v=>v+'% speed']];
 $('runchips').innerHTML=L?CH.filter(([k])=>L[k]!=null).map(([k,f])=>`<span class="chip${k==='state'&&/BLOCK|stop|fault/i.test(L[k])?'" style="border-color:var(--bad);color:#ffb3ba':''}">${f(L[k])}</span>`).join(''):'';
 $('hz').textContent=n.rate_hz??'-';$('drv').innerHTML=L?`driver <b style="color:${n.driver?'var(--warn)':'var(--mute)'}">${n.driver?'ENABLED':'off'}</b>${n.timed_out?' · timed out':''} · flags ${n.flags??'-'}`:'driver -';
 const r=n.payload_rms_m_s2;$('rms').textContent=r==null?'-':r.toFixed(3);
 if(r!=null){const pos=r<=0.2?r/0.2*20:r<=0.35?20+(r-0.2)/0.15*15:Math.min(100,35+(r-0.35)/0.65*65);$('needle').style.left=`calc(${pos}% - 1px)`;hist.push([Date.now()/1000,r]);}
 while(hist.length&&Date.now()/1000-hist[0][0]>65)hist.shift();
 if(L){axes($('imu1'),n.imu1);axes($('imu2'),n.imu2);}else{$('imu1').innerHTML=$('imu2').innerHTML='<div class="s">-</div>';}
 $('encL').textContent=n.encL??'-';$('encR').textContent=n.encR??'-';$('pwm').textContent=`PWM ${n.pwmL??'-'} / ${n.pwmR??'-'}`;
 $('near').textContent=l.nearest_m!=null?l.nearest_m.toFixed(2):'-';
 $('lid').textContent=l.rate_hz!=null?`${l.rate_hz} scans/s · ${l.points} pts · at ${l.nearest_deg}° · ahead ${l.ahead_m??'-'} m`:'-';
 $('evt').textContent=L&&L.last_event?L.last_event:'';drawHist();drawRadar(l);}
async function logs(){const A=await api('/logs');const L=logsAll?A:A.slice(0,5);$('logs').innerHTML=!A.length?'<div class="sub">No recordings yet</div>':L.map(g=>
 `<div class="lg"><div class="n">${g.name.split('/').pop()}</div><div class="d">${g.name.split('/')[0]} · ${new Date(g.mtime*1000).toLocaleString()}</div>`+
 g.files.map(f=>`<a href="/download?f=${encodeURIComponent(f.path)}">&#8595; ${f.name} <span style="color:var(--dim)">${f.kb} kB</span></a>`).join('')+'</div>').join('')
 +(A.length>5?`<button class="ghost" onclick="logsAll=!logsAll;logs()">${logsAll?'Show newest 5':'Show all '+A.length+' recordings'}</button>`:'');}
let camOn=false,wasRunning=false,mapTick=0,outOpen=false,logsAll=false,missionT=0,lastRun=null;
async function mission(){let M;try{M=await api('/mission');}catch(e){return;}
 const c=M.calib;$('calinfo').innerHTML=c?`calibrated ${c.when||''} · LiDAR forward ${c.lidar_forward_raw_deg}° · ~${c.speed_m_s_at_drive_pwm} m/s`:'<b style="color:var(--warn)">not calibrated: run Calibrate first</b>';
 $('mapsaved').innerHTML=M.map?`Saved map from your last Explore / Map by hand: <b>${M.map.name}</b> · ${M.markers.length} marker${M.markers.length==1?'':'s'} (Go to markers uses this; a new Explore replaces it)`:'No saved map yet. 1) Calibrate  2) Explore &amp; map (or Map by hand)  3) Go to markers.';
 $('mklist').innerHTML=M.markers.map(m=>`<div class="mki"><span class="mkid">${m.id}</span><div><b>${m.name}</b><div class="sub">seen ${m.sightings}× · spread ${(m.spread_m*100).toFixed(0)} cm</div></div><div class="sp"></div><button class="go mini" onclick="goMarker('${m.id}')">Go</button></div>`).join('')
  +(M.markers.length>1?`<button class="go mini all" onclick="goMarker('all')">Go to all ${M.markers.length}</button>`:'');
 const V=M.vib;const bl=(M.baselines||[]).slice(-4).reverse().map(b=>`${b.surface}${b.adaptive?' (adaptive)':''}: `+Object.entries(b.by_pwm).map(([p,v])=>`PWM ${p} p95 ${v==null?'-':v.toFixed(3)}`).join(', ')).join('<br>');
 $('vibinfo').innerHTML=(V?`<b>Vibration thresholds</b> (${V.made||''}): full speed below ${V.rms_release} · slow above ${V.rms_enter} · slowest ×${V.minimum_scale} at ${V.rms_full} m/s²`:'<b>Vibration thresholds:</b> not measured yet (Vibration baseline flat, then cardboard, then Set thresholds)')+(bl?`<br>Latest baselines (95th percentile, m/s²):<br>${bl}`:'');}
function goMarker(id){const el=document.getElementById('m_goto-targets');if(el)el.value=id;go('m_goto');}
function toggleOut(){outOpen=!outOpen;$('out').style.display=outOpen?'block':'none';$('outbtn').textContent=outOpen?'Hide output':'Show output';}
async function tick(){let s;try{await api('/heartbeat',{});s=await api('/status');}catch(e){$('conn').textContent='Disconnected';$('conndot').className='dot bad';return;}
 try{$('conn').textContent='Connected';$('conndot').className='dot ok';
  $('rundot').className='dot'+(s.running?' run':'');$('runtxt').textContent=s.running?`${s.name} · ${s.seconds}s`:'Idle';
  $('state').innerHTML=s.running?`<span class="dot run"></span> <b>${s.name}</b> running · ${s.seconds} s`:(s.name?`Finished: <b>${s.name}</b> (exit ${s.exit})`:'Idle');
  if(wasRunning&&!s.running){logs();if(s.exit&&s.exit!==0&&!outOpen)toggleOut();}wasRunning=s.running;
  manual=s.running&&(s.key==='manual'||s.key==='m_manual');$('pad').classList.toggle('show',manual);$('padtitle').textContent=s.key==='m_manual'?'Map by hand':'Manual drive';
  if(manual){const L=s.live||{};const st=L.state||'IDLE';$('padstate').textContent=st;
   $('padstate').style.color=st==='BLOCKED'?'var(--bad)':st==='DRIVE'?'var(--drive)':'var(--text)';
   if(L.cmd)$('padcmd').innerHTML=`PWM L ${L.cmd[0]} · R ${L.cmd[1]}${st==='BLOCKED'?' · <b style="color:var(--bad)">obstacle ahead: forward blocked</b>':''} · <span class="kbd">Esc</span> ends`;}
  $('camonbtn').className=s.camera.on?'on':'';$('camoffbtn').className=s.camera.on?'':'on';
  const img=$('camimg');
  if(s.camera.on&&!camOn){img.src='/camera.mjpg?'+Date.now();img.style.display='block';$('camph').style.display='none';camOn=true;}
  if(!s.camera.on&&camOn){img.removeAttribute('src');img.style.display='none';$('camph').style.display='block';camOn=false;}
  $('caminfo').textContent=s.camera.err?('error: '+s.camera.err):(s.camera.on?'live':'off');
  $('camchips').innerHTML=s.camera.on&&s.camera.info&&s.camera.info!=='no markers'?s.camera.info.split(', ').map(t=>`<span class="chip g">${t}</span>`).join(''):(s.camera.on?'<span class="chip">no markers</span>':'');
  renderLive(s.live,s.camera.on?s.camera.info:'');
  const L2=s.live||{};const mapOn=(s.running&&['map','m_cal','m_explore','m_manual','m_goto','vib_base'].includes(s.key))||(L2.map_t!=null);
  $('mappanel').style.display=mapOn?'block':'none';
  if(mapOn){mapTick=(mapTick+1)%2;if(!mapTick||!$('mapimg').src)$('mapimg').src='/map.png?'+Date.now();
   $('mapinfo').textContent=L2.map_scans!=null?`${L2.state||''} · path ${L2.map_path_m} m · markers ${(L2.markers||[]).length}`:'starting…';
   const vb=L2.vib;const vtxt=vb&&vb.ok?` · vibration ${vb.rms.toFixed(2)} m/s² · tilt ${vb.tilt.toFixed(1)}°${L2.adaptive?` · speed ×${vb.scale.toFixed(2)}${vb.active?' <b style="color:var(--warn)">slowing</b>':''}`:''}`:'';
   $('mapphase').innerHTML=L2.state?`<b>${L2.state}</b> ${L2.phase||''}${L2.front_m!=null&&L2.front_m<9?` · front ${L2.front_m.toFixed(2)} m`:''}${vtxt}${L2.rough_spots?` · ${L2.rough_spots} rough spots`:''}`:'';}
  if(s.running!==lastRun||Date.now()-missionT>4000){missionT=Date.now();lastRun=s.running;mission();}
  const D=(s.camera&&s.camera.dets)||[];
  $('lock').innerHTML=s.camera.on?(D.length?D.map(d=>`<div class="lk"><div class="nm">${d.station} <span class="sub">id ${d.id}</span></div>
   <div class="nums"><span><b>${d.dist_m.toFixed(2)}</b>m away</span><span><b>${d.bearing_deg>0?'+':''}${d.bearing_deg.toFixed(0)}°</b>bearing</span><span><b>${d.angle_deg.toFixed(0)}°</b>marker angle</span></div>
   <div class="brg"><i style="left:calc(${50+Math.max(-50,Math.min(50,d.bearing_deg/33*50))}% - 1px)"></i></div></div>`).join('')+'<div class="sub">Distances use an uncalibrated camera model, so they are approximate.</div>'
   :'<div class="sub">No marker in view. Hold a station marker in front of the camera.</div>'):'';
  const o=$('out'),atEnd=o.scrollTop+o.clientHeight>=o.scrollHeight-20;o.textContent=(s.screen&&s.screen.length&&s.running?s.screen:s.output).join('\n');if(atEnd)o.scrollTop=o.scrollHeight;
 }catch(e){console.error('display error',e);}}
let manual=false;const held=new Set();let sentZero=true;
const KEYMAP={ArrowUp:'up',KeyW:'up',ArrowDown:'down',KeyS:'down',ArrowLeft:'left',KeyA:'left',ArrowRight:'right',KeyD:'right'};
function showKeys(){document.querySelectorAll('.key').forEach(k=>k.classList.toggle('on',held.has(k.dataset.k)));}
function driveCmd(){const x=(held.has('up')?1:0)-(held.has('down')?1:0),z=(held.has('left')?1:0)-(held.has('right')?1:0);return {x,z,s:$('spd').value/100};}
async function sendDrive(){if(!manual){held.clear();showKeys();return;}const c=driveCmd();
 if(c.x||c.z){sentZero=false;try{await api('/drive',c);}catch(e){}}else if(!sentZero){sentZero=true;try{await api('/drive',{x:0,z:0,s:c.s});}catch(e){}}}
setInterval(sendDrive,100);
document.addEventListener('keydown',e=>{
 if(e.code==='Escape'){e.preventDefault();stopAll();return;}
 if(manual&&KEYMAP[e.code]){e.preventDefault();if(document.activeElement)document.activeElement.blur();if(!held.has(KEYMAP[e.code])){held.add(KEYMAP[e.code]);showKeys();sendDrive();}return;}
 if(e.code==='Space'&&!manual&&!['INPUT','SELECT'].includes(document.activeElement.tagName)){e.preventDefault();stopAll();}});
document.addEventListener('keyup',e=>{if(KEYMAP[e.code]){held.delete(KEYMAP[e.code]);showKeys();sendDrive();}});
window.addEventListener('blur',()=>{held.clear();showKeys();sendDrive();});
document.querySelectorAll('.key').forEach(k=>{const on=e=>{e.preventDefault();k.setPointerCapture&&k.setPointerCapture(e.pointerId);held.add(k.dataset.k);showKeys();sendDrive();};
 const off=()=>{held.delete(k.dataset.k);showKeys();sendDrive();};
 k.addEventListener('pointerdown',on);k.addEventListener('pointerup',off);k.addEventListener('pointercancel',off);k.addEventListener('lostpointercapture',off);});
load();logs();setInterval(tick,500);setInterval(()=>{fetch('/heartbeat',{method:'POST',body:'{}'}).catch(()=>{});},400);window.addEventListener('resize',()=>{drawHist();});
</script></body></html>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--repo', default=os.path.expanduser('~/vibration-aware-amr'))
    ap.add_argument('--port', type=int, default=8080)
    ap.add_argument('--nucleo', default='/dev/ttyACM0')
    ap.add_argument('--deadman', type=float, default=2.5, help='seconds without a heartbeat before stopping')
    a = ap.parse_args()
    repo = os.path.abspath(os.path.expanduser(a.repo))
    runner = Runner(repo, a.nucleo, CameraFeed(repo))
    threading.Thread(target=runner.watchdog, args=(a.deadman,), daemon=True).start()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def _send(self, code, body, ctype='application/json'):
            data = body if isinstance(body, bytes) else json.dumps(body).encode()
            self.send_response(code); self.send_header('Content-Type', ctype)
            self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data)

        def do_GET(self):
            route = self.path.split('?', 1)[0]
            if route == '/':
                self._send(200, PAGE.encode(), 'text/html; charset=utf-8')
            elif route == '/status':
                self._send(200, runner.status())
            elif route == '/camera.mjpg':
                def frame():
                    if runner.camera.running():
                        return runner.camera.frame()
                    if runner.mission_cam() is not None:
                        try:
                            return open('/tmp/amr_cam.jpg', 'rb').read()
                        except OSError:
                            return None
                    return False
                if frame() is False:
                    self._send(503, {'error': 'camera feed is off'}); return
                self.send_response(200)
                self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=frame')
                self.send_header('Cache-Control', 'no-cache'); self.end_headers()
                last = None
                try:
                    while True:
                        f = frame()
                        if f is False:
                            break
                        if f is not None and f != last:
                            self.wfile.write(b'--frame\r\nContent-Type: image/jpeg\r\nContent-Length: ' + str(len(f)).encode() + b'\r\n\r\n' + f + b'\r\n')
                            last = f
                        time.sleep(0.05)
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif route == '/map.png':
                try:
                    with open('/tmp/amr_map.png', 'rb') as fh:
                        data = fh.read()
                    self.send_response(200); self.send_header('Content-Type', 'image/png')
                    self.send_header('Cache-Control', 'no-store'); self.send_header('Content-Length', str(len(data)))
                    self.end_headers(); self.wfile.write(data)
                except OSError:
                    self._send(404, {'error': 'no map yet'})
            elif route == '/mission':
                self._send(200, mission_info())
            elif route == '/logs':
                self._send(200, list_logs(runner.repo))
            elif self.path.startswith('/download?'):
                from urllib.parse import urlparse, parse_qs
                f = parse_qs(urlparse(self.path).query).get('f', [''])[0]
                real = os.path.realpath(f)
                roots = [os.path.realpath(r) for r in log_roots(runner.repo)]
                if not any(real.startswith(r + os.sep) for r in roots) or not os.path.isfile(real):
                    self._send(404, {'error': 'not found'}); return
                with open(real, 'rb') as fh:
                    data = fh.read()
                self.send_response(200); self.send_header('Content-Type', 'application/octet-stream')
                self.send_header('Content-Disposition', f'attachment; filename="{os.path.basename(os.path.dirname(real))}_{os.path.basename(real)}"')
                self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data)
            elif route == '/demos':
                self._send(200, {k: dict(title=v['title'], params=v['params'], drives=v['drives'])
                                 for k, v in demos(runner.repo).items()})
            else:
                self._send(404, {'error': 'not found'})

        def do_POST(self):
            n = int(self.headers.get('Content-Length', 0) or 0)
            body = json.loads(self.rfile.read(n) or b'{}') if n else {}
            if self.path == '/heartbeat':
                runner.last_beat = time.monotonic(); self._send(200, {'ok': True})
            elif self.path == '/drive':                        # held keys for manual_drive.py (it ignores stale ones)
                if not (runner.running() and getattr(runner, 'key', None) in ('manual', 'm_manual')):
                    self._send(200, {'ok': False, 'msg': 'manual drive is not running'}); return
                try:
                    cmd = dict(t=time.time(), x=float(body.get('x', 0)), z=float(body.get('z', 0)), s=float(body.get('s', 0.5)))
                    tmp = DRIVE_FILE + '.tmp'
                    with open(tmp, 'w') as fh:
                        json.dump(cmd, fh)
                    os.replace(tmp, DRIVE_FILE)
                    runner.last_beat = time.monotonic()
                    self._send(200, {'ok': True})
                except (ValueError, TypeError, OSError) as e:
                    self._send(200, {'ok': False, 'msg': str(e)})
            elif self.path == '/start':
                ok, msg = runner.start(body.get('demo'), body.get('params'))
                self._send(200, {'ok': ok, 'msg': msg})
            elif self.path == '/camera/on':
                if runner.running() and runner.uses_camera:
                    self._send(200, {'ok': False, 'msg': 'a camera demo is running: stop it first'}); return
                runner.camera.start(); self._send(200, {'ok': True})
            elif self.path == '/camera/off':
                threading.Thread(target=runner.camera.stop, daemon=True).start(); self._send(200, {'ok': True})
            elif self.path == '/stop':
                threading.Thread(target=runner.stop, daemon=True).start(); self._send(200, {'ok': True})
            else:
                self._send(404, {'error': 'not found'})

    srv = ThreadingHTTPServer(('0.0.0.0', a.port), H)
    print(f'Robot control dashboard on port {a.port}. Open http://amr-pi.local:{a.port} on the laptop. Ctrl+C to quit.')
    print(f'Repo: {runner.repo}')
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        runner.stop('server shutting down'); runner.camera.stop(); srv.server_close()


if __name__ == '__main__':
    main()
