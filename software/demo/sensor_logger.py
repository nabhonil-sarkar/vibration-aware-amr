#!/usr/bin/env python3
"""Record all sensors (no driving): Nucleo telemetry at 100 Hz (both IMUs, encoders, flags) and every LiDAR scan.

    python3 sensor_logger.py --seconds 120            # Nucleo + LiDAR
    python3 sensor_logger.py --no-lidar

Writes ~/amr_logs/<time>_logger/ (see live_log.py) and the live values for the browser dashboard.
Read-only: sends no motor commands. The camera feed is shown and run by the dashboard itself.
"""
import argparse, os, sys, threading, time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from live_log import LiveLog, parse_t


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--seconds', type=float, default=120); ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--nucleo-port', default='/dev/ttyACM0'); ap.add_argument('--lidar-port', default='/dev/ttyUSB0')
    ap.add_argument('--lidar-offset', type=float, default=0.0); ap.add_argument('--lidar-ccw', action='store_true')
    a = ap.parse_args()
    log = LiveLog('logger')
    print(f'Logging to {log.dir}')
    stop = threading.Event()

    def nucleo():
        try:
            import serial
            ser = serial.Serial(a.nucleo_port, 230400, timeout=0.2)
            time.sleep(0.3); ser.reset_input_buffer()
            while not stop.is_set():
                d = parse_t(ser.readline().decode('ascii', 'replace'))
                if d:
                    log.nucleo(d)
            ser.close()
        except Exception as e:
            log.event(f'Nucleo error: {type(e).__name__}: {e}'); print('Nucleo error:', e)

    def lidar():
        lid = None
        try:
            from rplidar import RPLidar
            lid = RPLidar(a.lidar_port, baudrate=115200)
            for scan in lid.iter_scans(max_buf_meas=3000, min_len=5):
                if stop.is_set():
                    break
                pts = []
                for q, ang, dist in scan:
                    if q and dist > 0:
                        x = ang - a.lidar_offset
                        pts.append((wrap(x if a.lidar_ccw else -x), dist / 1000.0))
                log.lidar(pts)
        except Exception as e:
            log.event(f'LiDAR error: {type(e).__name__}: {e}'); print('LiDAR error:', e)
        finally:
            if lid is not None:
                try:
                    lid.stop(); lid.stop_motor(); lid.disconnect()
                except Exception:
                    pass

    ts = [threading.Thread(target=nucleo, daemon=True)]
    if not a.no_lidar:
        ts.append(threading.Thread(target=lidar, daemon=True))
    for t in ts:
        t.start()
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < a.seconds:
            time.sleep(1.0)
            n = log.state.get('nucleo', {}); l = log.state.get('lidar', {})
            i2 = n.get('imu2'); rms = n.get('payload_rms_m_s2')
            print(f"{time.monotonic() - t0:5.0f} s  nucleo {n.get('rate_hz', 0):5.1f} Hz  enc {n.get('encL', 0)}/{n.get('encR', 0)}"
                  f"  payload {i2}  rms {rms}  |  lidar {l.get('rate_hz', 0):4.1f}/s nearest {l.get('nearest_m', '-')} m")
    except KeyboardInterrupt:
        print('stopped by Ctrl+C')
    finally:
        stop.set(); time.sleep(0.6); log.close()
        print(f'Saved: {log.dir}')


if __name__ == '__main__':
    main()
