"""Payload vibration, tilt and vibration-aware speed scaling for mission.py.

The vibration metric uses the filter in software/vibration_aware_control/core.py (the controller in the report):
payload acceleration, high-pass 1 Hz (removes gravity), low-pass, RMS over the last 0.5 s, in m/s^2.
The low-pass is 45 Hz here (the IMU's own filter is ~44 Hz, sampling 100 Hz), not core.py's 20 Hz: on the robot the
cardboard edges show up as short jolts whose energy is mostly above 20 Hz, which the 20 Hz band smooths away.
The 1-20 Hz value is still computed and logged (rms20) for comparison with the report.
The speed-scaling law is the same as core.Controller.step: hysteresis between rms_release and rms_enter,
a scale that falls linearly to minimum_scale at rms_full, falling fast (2 /s) and recovering slowly (0.2 /s).
The thresholds come from ~/amr_vibration.json, written by vib_thresholds.py from YOUR measured baselines;
until then core.py's illustrative defaults are used (and reported as such).
"""
import json, math, os, sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'vibration_aware_control'))
try:
    from vibration_aware_control.core import Config, Controller  # noqa: E402  (the report's controller)
except Exception:                                                  # never let a missing package stop the robot
    from collections import deque
    from dataclasses import dataclass

    @dataclass(frozen=True)
    class Config:
        adaptive: bool = True
        highpass_hz: float = 1.0
        lowpass_hz: float = 20.0
        window_s: float = 0.5
        imu_timeout_s: float = 0.10
        rms_release: float = 0.20
        rms_enter: float = 0.35
        rms_full: float = 1.00
        minimum_scale: float = 0.25
        scale_fall_per_s: float = 2.0
        scale_rise_per_s: float = 0.20
        max_accel_component: float = 60.0

    class Controller:                                              # same filter as core.Controller.feed_imu
        def __init__(self, config=None):
            self.cfg = config or Config(); self.invalidate_imu()

        def invalidate_imu(self, reason=''):
            self.samples, self.energy, self.rms = deque(), 0.0, 0.0
            self.previous_raw, self.imu_time, self.hp, self.lp = None, None, [0.0] * 3, [0.0] * 3

        def feed_imu(self, acc, now):
            if any(not math.isfinite(x) or abs(x) > self.cfg.max_accel_component for x in acc):
                self.invalidate_imu(); return False
            dt = None if self.imu_time is None else now - self.imu_time
            if dt is not None and (dt <= 0 or dt > self.cfg.imu_timeout_s):
                self.invalidate_imu(); dt = None
            self.imu_time = now
            if self.previous_raw is None or dt is None:
                self.previous_raw = tuple(acc); return True
            hp_a = 1 / (1 + 2 * math.pi * self.cfg.highpass_hz * dt); lp_a = 1 - math.exp(-2 * math.pi * self.cfg.lowpass_hz * dt)
            for i, x in enumerate(acc):
                self.hp[i] = hp_a * (self.hp[i] + x - self.previous_raw[i]); self.lp[i] += lp_a * (self.hp[i] - self.lp[i])
            self.previous_raw = tuple(acc)
            pw = sum(x * x for x in self.lp); self.samples.append((now, pw)); self.energy += pw
            while self.samples and self.samples[0][0] < now - self.cfg.window_s:
                self.energy -= self.samples.popleft()[1]
            self.rms = math.sqrt(max(0.0, self.energy / len(self.samples))); return True

G = 9.80665
LSB_PER_G = 8192.0                      # firmware sets +-4 g
VIB_CONFIG = '~/amr_vibration.json'


def load_thresholds(path=VIB_CONFIG):
    d = Config()
    out = dict(rms_release=d.rms_release, rms_enter=d.rms_enter, rms_full=d.rms_full, minimum_scale=d.minimum_scale,
               scale_fall_per_s=d.scale_fall_per_s, scale_rise_per_s=d.scale_rise_per_s, source='core.py defaults (not measured)')
    try:
        j = json.load(open(os.path.expanduser(path)))
        for k in ('rms_release', 'rms_enter', 'rms_full', 'minimum_scale', 'scale_fall_per_s', 'scale_rise_per_s'):
            if k in j:
                out[k] = float(j[k])
        out['source'] = j.get('source', path)
    except (OSError, ValueError):
        pass
    return out


class VibMonitor:
    """Feed it every Nucleo telemetry line (100 Hz). Gives rms, tilt and the adaptive speed scale."""

    def __init__(self, thresholds=None, adaptive=False, lowpass_hz=45.0):
        self.th = thresholds or load_thresholds()
        self.adaptive = adaptive
        self.ctl = Controller(Config(adaptive=True, lowpass_hz=lowpass_hz))   # only its filter (feed_imu) is used
        self.ctl20 = Controller(Config(adaptive=True))                      # core.py's 1-20 Hz band, for comparison
        self.scale, self.active, self.last_t = 1.0, False, None
        self.grav = None; self.grav0 = None; self.n_ref = 0
        self.tilt_deg = 0.0
        self.ok = False
        self.preview_cap = 1.0                              # set from outside: rough ground known ahead

    @property
    def rms(self):
        return self.ctl.rms

    @property
    def rms20(self):
        return self.ctl20.rms

    def feed(self, t_s, ax, ay, az, ok=True):
        if not ok:
            self.ok = False
            self.ctl.invalidate_imu(); self.ctl20.invalidate_imu()
            return
        a = [ax / LSB_PER_G * G, ay / LSB_PER_G * G, az / LSB_PER_G * G]
        self.ok = self.ctl.feed_imu(a, t_s)
        self.ctl20.feed_imu(a, t_s)
        # tilt: slow average of the acceleration = gravity direction; angle from the start (robot standing still)
        k = 0.02
        self.grav = a if self.grav is None else [g + k * (x - g) for g, x in zip(self.grav, a)]
        if self.n_ref < 100:
            self.n_ref += 1
            if self.n_ref == 100:
                self.grav0 = list(self.grav)
        elif self.grav0:
            dot = sum(p * q for p, q in zip(self.grav, self.grav0))
            n = math.sqrt(sum(p * p for p in self.grav)) * math.sqrt(sum(q * q for q in self.grav0))
            self.tilt_deg = math.degrees(math.acos(max(-1.0, min(1.0, dot / n)))) if n > 0 else 0.0
        self._scale(t_s)

    def _scale(self, t):
        th = self.th
        dt = 0.0 if self.last_t is None else max(0.0, min(0.2, t - self.last_t))
        self.last_t = t
        r = self.rms
        if r >= th['rms_enter']:
            self.active = True
        elif r <= th['rms_release']:
            self.active = False
        target = 1.0
        if self.adaptive and self.active:
            frac = max(0.0, min(1.0, (r - th['rms_release']) / (th['rms_full'] - th['rms_release'])))
            target = 1 - frac * (1 - th['minimum_scale'])
        if self.adaptive:
            target = min(target, self.preview_cap)
        step = target - self.scale
        self.scale += max(-th['scale_fall_per_s'] * dt, min(th['scale_rise_per_s'] * dt, step))

    def state(self):
        return dict(rms=round(self.rms, 3), rms20=round(self.rms20, 3), scale=round(self.scale, 2), tilt=round(self.tilt_deg, 2),
                    active=self.active, ok=self.ok)


def stats(vals):
    v = sorted(x for x in vals if x is not None and math.isfinite(x))
    if not v:
        return None
    pick = lambda q: v[min(len(v) - 1, int(round(q * (len(v) - 1))))]
    m = sum(v) / len(v)
    return dict(n=len(v), mean=round(m, 4), p50=round(pick(0.5), 4), p95=round(pick(0.95), 4), max=round(v[-1], 4),
                std=round(math.sqrt(sum((x - m) ** 2 for x in v) / len(v)), 4))
