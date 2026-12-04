#!/usr/bin/env python3
"""Turn your measured vibration baselines into the vibration-aware controller's thresholds.

Reads the latest FLAT and CARDBOARD (rough) baselines from ~/amr_vibration/baselines/ (written by
mission.py --mode vibe) and writes ~/amr_vibration.json, which mission.py --adaptive uses.

Rules (payload vibration = 0.5 s RMS, m/s^2, the metric of vibration_aware_control/core.py):
  drive PWM      = the highest PWM in the flat baseline (the normal driving speed)
  rms_release    = 1.1 x the flat 95th percentile at that PWM  -> back to full speed below this
  rms_enter      = 1.3 x rms_release, but at most half-way to the rough median -> start slowing above this
  rms_full       = the rough 95th percentile at the drive PWM   -> slowest speed at or above this
  minimum_scale  = slow PWM / drive PWM, where slow PWM is the PWM at which the rough-ground 95th percentile
                   comes down to the flat 95th percentile (linear interpolation over the rough speed sweep);
                   if even the slowest rough run is rougher than flat, its PWM is used and this is reported.
Usage:  python3 vib_thresholds.py [--flat FILE] [--rough FILE] [--rough-label cardboard] [--sim]
"""
import argparse, glob, json, os, sys, time


def runs(label, sim, adaptive=False):
    root = os.path.expanduser('~/amr_vibration/baselines')
    files = []
    for f in sorted(glob.glob(os.path.join(root, '*.json'))):
        try:
            d = json.load(open(f))
        except (OSError, ValueError):
            continue
        if d.get('surface') == label and bool(d.get('adaptive')) == adaptive and bool(d.get('simulated')) == sim:
            files.append(f)
    return files


def latest(label, sim, adaptive=False):
    f = runs(label, sim, adaptive)
    return f[-1] if f else None


def merged_rough(label, sim, after_name):
    """All rough runs made after the latest flat run, combined by PWM (the newest run wins for a PWM)."""
    used, by_pwm, zone = [], {}, None
    for f in runs(label, sim):
        if os.path.basename(f) < after_name:
            continue
        d = json.load(open(f))
        used.append(os.path.basename(f))
        by_pwm.update(d['by_pwm'])
        zone = d.get('zone_m') or zone
    return used, dict(by_pwm=by_pwm, zone_m=zone)


def curve(d, part=None):
    """[(pwm, rms stats)]: for a rough baseline with a patch, only the samples ON the patch."""
    out = []
    for k, v in d['by_pwm'].items():
        q = v.get('rms_' + part) if part else None
        q = q or v.get('rms')
        if q:
            out.append((int(k), q))
    return sorted(out)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--flat'); ap.add_argument('--rough'); ap.add_argument('--rough-label', default='cardboard')
    ap.add_argument('--sim', action='store_true', help='use SIMULATED baselines (offline check)')
    ap.add_argument('--out', default='~/amr_vibration.json')
    a = ap.parse_args(argv)
    ff = a.flat or latest('flat', a.sim)
    if not ff:
        sys.exit('no flat baseline yet: run "Vibration baseline" with surface = flat first')
    F = json.load(open(ff))
    if a.rough:
        R = json.load(open(a.rough)); used = [os.path.basename(a.rough)]
    else:
        used, R = merged_rough(a.rough_label, a.sim, os.path.basename(ff))
    if not used:
        sys.exit(f'no {a.rough_label} baseline made after the flat one ({os.path.basename(ff)}): '
                 f'run "Vibration baseline" with surface = {a.rough_label}')
    rf = ' + '.join(used)
    print(f'{a.rough_label} runs used: {rf}')
    fc, rc = curve(F), curve(R, 'on')
    if R.get('zone_m'):
        print(f'{a.rough_label}: using only the samples on the patch, {R["zone_m"][0]:.2f}-{R["zone_m"][1]:.2f} m along the pass')
    else:
        print(f'NOTE: no patch position in the {a.rough_label} baseline: all its samples are used (mixed with flat floor)')
    if not fc or not rc:
        sys.exit('a baseline has no steady-driving samples; run it again')
    drive_pwm, fl = fc[-1]
    rough_at = min(rc, key=lambda pr: abs(pr[0] - drive_pwm))
    if rough_at[0] != drive_pwm:
        print(f'note: no {a.rough_label} run at PWM {drive_pwm}; using its PWM {rough_at[0]} run')
    rl = rough_at[1]
    flat95 = fl['p95']
    release = round(1.1 * flat95, 3)
    enter = 1.3 * release
    if rl['p50'] > release:
        enter = min(enter, (release + rl['p50']) / 2)
    enter = round(max(enter, release + 0.01), 3)
    full = round(max(rl['p95'], enter * 1.2), 3)
    notes = []
    if rl['p50'] < 1.2 * flat95:
        notes.append(f'{a.rough_label} is barely rougher than flat ({rl["p50"]:.3f} vs {flat95:.3f} m/s2): '
                     'the controller will rarely act; use rougher ground or a faster drive PWM')
    # slow PWM: where the rough p95 drops to the flat p95
    slow = None
    for (p0, s0), (p1, s1) in zip(rc, rc[1:]):
        if s0['p95'] <= flat95 <= s1['p95']:
            slow = p0 + (p1 - p0) * (flat95 - s0['p95']) / max(1e-9, s1['p95'] - s0['p95'])
            break
    if slow is None:
        if rc[0][1]['p95'] <= flat95:
            slow = rc[0][0]
            notes.append(f'even the slowest {a.rough_label} run is smoother than flat at full speed')
        else:
            slow = rc[0][0]
            notes.append(f'even at PWM {rc[0][0]} the {a.rough_label} p95 ({rc[0][1]["p95"]:.3f}) is above flat '
                         f'({flat95:.3f}): slowest tested speed used; a slower sweep point would tell more')
    min_scale = round(max(0.2, min(1.0, slow / drive_pwm)), 3)
    if len(rc) < 2:
        min_scale = 0.5
        notes.append(f'only one {a.rough_label} speed measured, so the slowest speed is a PROVISIONAL 0.5 x: '
                     f'run the {a.rough_label} baseline again at slower PWMs (e.g. "500 700") and set thresholds again')
    out = dict(rms_release=release, rms_enter=enter, rms_full=full, minimum_scale=min_scale,
               scale_fall_per_s=2.0, scale_rise_per_s=0.2, drive_pwm=drive_pwm, slow_pwm=round(slow),
               flat_p95=flat95, rough_p50=rl['p50'], rough_p95=rl['p95'],
               source=f'measured: {os.path.basename(ff)} + {rf}' + (' (SIMULATED)' if a.sim else ''),
               made=time.strftime('%Y-%m-%d %H:%M'), notes=notes,
               rough_curve={str(p): s['p95'] for p, s in rc})
    path = os.path.expanduser(a.out + ('.sim' if a.sim and a.out == '~/amr_vibration.json' else ''))
    json.dump(out, open(path, 'w'), indent=1)
    print(f'flat  ({os.path.basename(ff)}): PWM {drive_pwm}: p95 {flat95:.3f} m/s2')
    print(f'{a.rough_label}: ' + ', '.join(f'PWM {p}: p95 {s["p95"]:.3f}' for p, s in rc))
    print(f'-> full speed again below {release:.3f}, start slowing above {enter:.3f}, slowest at {full:.3f} m/s2')
    print(f'-> slowest speed {min_scale:.2f} x drive PWM (about PWM {round(slow)}), where {a.rough_label} matches flat')
    for n in notes:
        print('NOTE:', n)
    print(f'saved {path}')


if __name__ == '__main__':
    main()
