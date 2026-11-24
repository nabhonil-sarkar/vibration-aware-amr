#!/usr/bin/env python3
"""Analyse vibration trial runs logged by run_trial.py.

    python3 analyse_trials.py trial_runs --out trial_results

For each run (one .csv + one .json from run_trial.py) it computes, over the driving window only
(from enable to the distance being reached):
  payload RMS     vector RMS of the payload-IMU acceleration, band-passed 1-20 Hz, m/s^2
  payload peak    largest vector magnitude of the same band-passed signal, m/s^2
  chassis RMS     the same measure for the other IMU (if it was read)
  ratio           payload RMS / chassis RMS (what the deck mounts remove; < 1 = attenuation)
  journey time    from enable to the distance being reached, s
Runs are grouped by deck, mode and requested speed; each group gets n, mean and standard deviation.
For every (deck, speed) with both modes, the adaptive mean is compared with the fixed mean:
percentage change in payload RMS and in journey time, against the targets (<= -20 % RMS, <= +20 % time).

Outputs: runs.csv, summary.csv, summary.md and rms_vs_time.png in --out.
Runs that did not reach the distance are listed with their end reason and left out of the statistics.
Any run made with --simulate is labelled SIMULATED everywhere it appears.
"""
import argparse
import csv
import glob
import json
import math
import os
import statistics as st
import sys

import numpy as np

G = 9.80665
LSB = 8192.0
FS = 100.0


def bandpass(x, lo=1.0, hi=20.0, fs=FS):
    """Zero-phase 2nd-order Butterworth band-pass if SciPy is present, else first-order HP+LP."""
    try:
        from scipy.signal import butter, sosfiltfilt
        sos = butter(2, [lo, hi], btype='band', fs=fs, output='sos')
        return sosfiltfilt(sos, x, axis=0), 'Butterworth 2nd order, zero phase (SciPy)'
    except ImportError:
        dt = 1 / fs
        a_hp = 1 / (1 + 2 * math.pi * lo * dt)
        a_lp = 1 - math.exp(-2 * math.pi * hi * dt)
        y = np.zeros_like(x); hp = np.zeros(x.shape[1]); lp = np.zeros(x.shape[1])
        for i in range(1, len(x)):
            hp = a_hp * (hp + x[i] - x[i - 1]); lp += a_lp * (hp - lp); y[i] = lp
        return y, 'first-order high-pass + low-pass (no SciPy)'


def analyse_run(csv_path, meta):
    with open(csv_path) as fh:
        rows = list(csv.DictReader(fh))
    if len(rows) < 50:
        return None, 'too few rows'
    ms = np.array([int(r['ms']) for r in rows], float)
    t = (ms - ms[0]) / 1000
    gaps = np.diff(ms)
    pay = meta.get('payload_imu', 2)
    cha = 1 if pay == 2 else 2

    def imu(k):
        return np.array([[int(r[f'a{ax}{k}']) for ax in 'xyz'] for r in rows], float) / LSB * G
    P, C = imu(pay), imu(cha)
    Pf, method = bandpass(P)
    Cf, _ = bandpass(C)
    t0, t1 = meta.get('motion_start_s'), meta.get('motion_end_s')
    if t0 is None or t1 is None:
        return None, meta.get('end_reason', 'no motion window')
    win = (t >= t0) & (t <= t1)
    pm = np.sqrt((Pf[win] ** 2).sum(axis=1))
    out = {'payload_rms': float(np.sqrt((pm ** 2).mean())), 'payload_peak': float(pm.max())}
    chassis_read = np.abs(C).sum() > 0
    if chassis_read:
        cm = np.sqrt((Cf[win] ** 2).sum(axis=1))
        out['chassis_rms'] = float(np.sqrt((cm ** 2).mean()))
        out['ratio'] = out['payload_rms'] / out['chassis_rms'] if out['chassis_rms'] > 0 else float('nan')
    else:
        out['chassis_rms'] = out['ratio'] = float('nan')
    out['journey_time'] = float(meta['journey_time_s'])
    out['samples'] = int(win.sum())
    out['max_gap_ms'] = float(gaps.max())
    out['late_samples'] = int((gaps > 15).sum())
    out['filter'] = method
    return out, 'ok'


def mean_sd(v):
    v = [x for x in v if not math.isnan(x)]
    if not v:
        return float('nan'), float('nan'), 0
    return st.mean(v), (st.stdev(v) if len(v) > 1 else float('nan')), len(v)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('runs', help='folder with run_trial.py logs')
    ap.add_argument('--out', default='trial_results')
    a = ap.parse_args()
    metas = sorted(glob.glob(os.path.join(a.runs, '*.json')))
    if not metas:
        sys.exit('no .json run files found in ' + a.runs)
    os.makedirs(a.out, exist_ok=True)
    runs, skipped, simulated = [], [], False
    for mpath in metas:
        meta = json.load(open(mpath))
        simulated |= meta.get('data_type', '').startswith('SIMULATED')
        csv_path = mpath[:-5] + '.csv'
        name = os.path.basename(mpath)[:-5]
        if meta.get('end_reason') != 'distance_reached' or not os.path.exists(csv_path):
            skipped.append((name, meta.get('end_reason', 'missing csv'))); continue
        res, why = analyse_run(csv_path, meta)
        if res is None:
            skipped.append((name, why)); continue
        res.update(run=name, mode=meta['mode'], speed=meta['requested_speed_m_s'], deck=meta.get('deck', ''),
                   simulated=meta.get('data_type', '').startswith('SIMULATED'))
        runs.append(res)
    tag = 'SIMULATED ' if simulated else ''
    keys = ['run', 'deck', 'mode', 'speed', 'payload_rms', 'payload_peak', 'chassis_rms', 'ratio',
            'journey_time', 'samples', 'late_samples', 'max_gap_ms', 'simulated']
    with open(os.path.join(a.out, 'runs.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=keys, extrasaction='ignore'); w.writeheader(); w.writerows(runs)

    groups = {}
    for r in runs:
        groups.setdefault((r['deck'], r['mode'], r['speed']), []).append(r)
    metrics = ['payload_rms', 'payload_peak', 'chassis_rms', 'ratio', 'journey_time']
    summary = []
    for (deck, mode, speed), rs in sorted(groups.items()):
        row = {'deck': deck, 'mode': mode, 'speed': speed, 'n': len(rs)}
        for m in metrics:
            mu, sd, _ = mean_sd([r[m] for r in rs]); row[m + '_mean'] = mu; row[m + '_sd'] = sd
        summary.append(row)
    with open(os.path.join(a.out, 'summary.csv'), 'w', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=list(summary[0].keys()) if summary else ['deck']); w.writeheader(); w.writerows(summary)

    comps = []
    for s in summary:
        if s['mode'] != 'adaptive':
            continue
        base = next((b for b in summary if b['mode'] == 'fixed' and b['deck'] == s['deck'] and b['speed'] == s['speed']), None)
        if base:
            d_rms = 100 * (s['payload_rms_mean'] / base['payload_rms_mean'] - 1)
            d_t = 100 * (s['journey_time_mean'] / base['journey_time_mean'] - 1)
            p = float('nan')
            try:
                from scipy.stats import ttest_ind
                A = [r['payload_rms'] for r in groups[(s['deck'], 'adaptive', s['speed'])]]
                B = [r['payload_rms'] for r in groups[(s['deck'], 'fixed', s['speed'])]]
                if len(A) > 1 and len(B) > 1:
                    p = float(ttest_ind(A, B, equal_var=False).pvalue)
            except ImportError:
                pass
            comps.append({'deck': s['deck'], 'speed': s['speed'], 'rms_change_pct': d_rms, 'time_change_pct': d_t,
                          'welch_p_rms': p, 'n_adaptive': s['n'], 'n_fixed': base['n'],
                          'target_met': d_rms <= -20 and d_t <= 20})

    def f(x, nd=3):
        return 'n/a' if x is None or (isinstance(x, float) and math.isnan(x)) else f'{x:.{nd}f}'
    md = [f'# {tag}Vibration trial summary', '',
          'Payload RMS and peak: payload IMU, band-passed 1-20 Hz, driving window only. '
          'Values are mean +- standard deviation over the runs in each group.', '']
    if simulated:
        md += ['**SIMULATED data from run_trial.py --simulate. Not a robot result.**', '']
    md += ['| Deck | Mode | Speed (m/s) | n | Payload RMS (m/s^2) | Payload peak (m/s^2) | Chassis RMS (m/s^2) | Payload/chassis | Journey time (s) |',
           '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for s in summary:
        md.append(f"| {s['deck']} | {s['mode']} | {s['speed']:.3f} | {s['n']} | "
                  + ' | '.join(f"{f(s[m + '_mean'])} +- {f(s[m + '_sd'])}" for m in metrics) + ' |')
    md += ['', '| Deck | Speed (m/s) | Change in payload RMS | Change in journey time | Welch p (RMS) | Target met (<= -20 % RMS, <= +20 % time) |',
           '| --- | --- | --- | --- | --- | --- |']
    for c in comps:
        md.append(f"| {c['deck']} | {c['speed']:.3f} | {c['rms_change_pct']:+.1f} % | {c['time_change_pct']:+.1f} % | "
                  f"{f(c['welch_p_rms'])} | {'yes' if c['target_met'] else 'no'} |")
    if skipped:
        md += ['', 'Runs left out of the statistics:', ''] + [f'- {n}: {why}' for n, why in skipped]
    if runs:
        md += ['', f"Filter: {runs[0]['filter']}. Largest gap between samples: {max(r['max_gap_ms'] for r in runs):.0f} ms; "
               f"samples more than 15 ms late: {sum(r['late_samples'] for r in runs)}."]
    open(os.path.join(a.out, 'summary.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md))

    try:
        import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7.5, 5))
        palette = {'fixed': ['#1C3D8C', '#4C6EF5', '#91A7FF'], 'adaptive': ['#B03A00', '#E8590C', '#FFA94D']}
        markers = {'rigid': 'o', 'isolated': 's'}
        speeds = {m: sorted({k[2] for k in groups if k[1] == m}, reverse=True) for m in palette}
        colours = {}
        for (deck, mode, speed) in groups:
            lst = palette.get(mode, ['k']); colours[(mode, speed)] = lst[min(speeds.get(mode, [speed]).index(speed), len(lst) - 1)] if mode in palette else 'k'
        for (deck, mode, speed), rs in sorted(groups.items()):
            x = [r['journey_time'] for r in rs]; y = [r['payload_rms'] for r in rs]
            lab = f'{mode} {speed:.2f} m/s, {deck}'
            ax.scatter(x, y, c=colours[(mode, speed)], marker=markers.get(deck, 'o'), alpha=0.45, s=30)
            mx, sx, _ = mean_sd(x); my, sy, _ = mean_sd(y)
            ax.errorbar(mx, my, xerr=0 if math.isnan(sx) else sx, yerr=0 if math.isnan(sy) else sy,
                        fmt=markers.get(deck, 'o'), c=colours[(mode, speed)], ms=9, capsize=4, label=lab)
        ax.set_xlabel('Journey time (s)'); ax.set_ylabel('Payload RMS, 1-20 Hz (m/s$^2$)')
        ax.set_title(f'{tag}Payload vibration against journey time (mean +- SD)')
        ax.grid(alpha=0.3); ax.legend(fontsize=8)
        fig.tight_layout(); fig.savefig(os.path.join(a.out, 'rms_vs_time.png'), dpi=150)
    except ImportError:
        print('matplotlib not installed: no chart')
    return 0


if __name__ == '__main__':
    sys.exit(main())
