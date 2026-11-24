# SIMULATED Vibration trial summary

Payload RMS and peak: payload IMU, band-passed 1-20 Hz, driving window only. Values are mean +- standard deviation over the runs in each group.

**SIMULATED data from run_trial.py --simulate. Not a robot result.**

| Deck | Mode | Speed (m/s) | n | Payload RMS (m/s^2) | Payload peak (m/s^2) | Chassis RMS (m/s^2) | Payload/chassis | Journey time (s) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| rigid | adaptive | 0.100 | 3 | 0.501 +- 0.000 | 3.064 +- 0.022 | 0.714 +- 0.001 | 0.701 +- 0.001 | 24.833 +- 0.023 |
| rigid | fixed | 0.060 | 1 | 0.460 +- n/a | 1.466 +- n/a | 0.656 +- n/a | 0.701 +- n/a | 33.640 +- n/a |
| rigid | fixed | 0.100 | 3 | 0.982 +- 0.001 | 3.139 +- 0.008 | 1.401 +- 0.001 | 0.701 +- 0.000 | 20.380 +- 0.000 |

| Deck | Speed (m/s) | Change in payload RMS | Change in journey time | Welch p (RMS) | Target met (<= -20 % RMS, <= +20 % time) |
| --- | --- | --- | --- | --- | --- |
| rigid | 0.100 | -49.0 % | +21.9 % | 0.000 | no |

Filter: Butterworth 2nd order, zero phase (SciPy). Largest gap between samples: 10 ms; samples more than 15 ms late: 0.
