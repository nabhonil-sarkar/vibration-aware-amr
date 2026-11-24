# Vibration trials

Scripts for the vibration comparison in the report (fixed slow, fixed fast, adaptive). Written 25 November 2026.

**Status: tested offline only, against a simulated Nucleo (7 tests pass). Not yet run on the robot.** The numbers in `sample_results_SIMULATED` come from that simulation and say nothing about the real robot.

| File | Purpose |
| --- | --- |
| `imu_check.py` | Prints both IMUs in g through the Nucleo, for the wiring check and the tilt test |
| `run_trial.py` | One run: drives straight for a set distance, logs every telemetry line, stops |
| `analyse_trials.py` | Payload RMS and peak (1–20 Hz), chassis RMS, ratio and journey time per run; mean ± SD per mode; chart |
| `test_run_trial.py` | Offline tests of the runner against its simulated Nucleo |

The runner uses the controller core in `../vibration_aware_control` and needs only Python 3 and `pyserial` on the Pi. The analysis needs `numpy`; `scipy` and `matplotlib` are used if present.

## Before the first run

1. Both IMUs wired and read: `python3 imu_check.py --seconds 20`. Tilt the robot nose down, then left side down, and note which axis reads about ±1 g.
2. **Counts per wheel turn.** Mark a wheel, run `python3 ../../firmware/drive_link_test.py --watch`, turn the wheel by hand exactly 10 times and divide the count change by 10. Every run needs this number (`--counts-per-rev`).
3. Wheels off the ground first: `python3 run_trial.py --mode fixed --speed 0.06 --distance 0.5 --counts-per-rev N --label bench`. Both wheels must turn forwards and the script must end with `distance_reached`.
4. If the Nucleo's speed loop does not hold the speed, use open loop instead: add `--drive pwm --pwm-at-speed P`, where P is the PWM that gives the chosen speed.

## The trial

- Course: a straight 2 m run on a smooth floor with one bump strip (for example a taped cable or a 3 mm strip) about halfway. Mark the start line and put the robot in the same place each time.
- Payload: the same object on the deck for every run; note its mass with `--payload-kg`.
- Speeds: choose a fast speed the robot actually reaches (the calculated no-load top speed is about 0.14 m/s) and a slow speed of about 60 % of it.
- Five runs of each mode, alternating the order to spread battery and warm-up effects:

```bash
python3 run_trial.py --mode fixed    --speed 0.06 --distance 2 --counts-per-rev N --label slow_1 --payload-kg 0.5
python3 run_trial.py --mode fixed    --speed 0.10 --distance 2 --counts-per-rev N --label fast_1 --payload-kg 0.5
python3 run_trial.py --mode adaptive --speed 0.10 --distance 2 --counts-per-rev N --label adapt_1 --payload-kg 0.5
```

- If isolators are fitted, repeat with `--deck isolated`.
- Keep every run, including failed ones; the analysis lists them with their end reason.

## Analysis

```bash
python3 analyse_trials.py trial_runs --out trial_results
```

This writes `runs.csv`, `summary.csv`, `summary.md` and `rms_vs_time.png`. The headline row compares adaptive with fixed at the same requested speed against the targets: at least 20 % lower payload RMS for no more than 20 % longer journey time.

## Limits

- Feedback acts after vibration is measured; the first bump of a rough patch is met at full speed.
- The end of each run is an abrupt stop (the S command), the same in every mode, outside the measured window.
- The 1–20 Hz band removes slow motion and gravity; it is a comparison measure for this robot, not an absolute vibration level.
- Not safety-rated. Keep the relay cut-off within reach.
