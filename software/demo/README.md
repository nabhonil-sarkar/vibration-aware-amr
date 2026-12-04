# Robot demo software (Raspberry Pi 5)

Everything here runs on the Pi and is started from the browser dashboard:

```
python3 robot_control_server.py --repo ~/vibration-aware-amr     # then open http://amr-pi.local:8080
```

(on the robot it runs as the `amr-control` systemd service).

The Nucleo-F401RE base controller runs `firmware/nucleo_f401re_l298n` (v0.3). It drives an L298N with the ENA/ENB
jumpers fitted. Speed is set by PWM on IN1/IN3 and direction by IN2/IN4, with a 0.5 s command timeout.

## Dashboard sections

| Section | Card | Script | What it does |
|---|---|---|---|
| Mission | Calibrate | `mission.py --mode calibrate` | Spins left slowly and drives ~30 cm. It learns which way a turn moves the SLAM heading, where robot-forward is in the LiDAR's angles, which chassis-gyro axis matches a turn, and which LiDAR angles the robot's own body blocks. Saved to `~/amr_config.json`. |
| Mission | Explore & map | `mission.py --mode explore` | Visits viewpoints spread over the free space (A* paths) and spins 360 deg at each so the camera can find ArUco markers. Builds a LiDAR SLAM map (BreezySLAM, gyro-aided in turns) and saves map, LiDAR hits, markers and rough spots to `~/amr_maps/<time>/`. |
| Mission | Map by hand | `mission.py --mode map_manual` | Same mapping and marker logging, driven with the arrow keys. |
| Mission | Go to markers | `mission.py --mode goto` | Finds the robot on the saved map by matching one LiDAR scan to it (global search, likelihood field plus negative evidence). Then it plans and drives to each marker's stand-off point. It refuses to start if the match is ambiguous. |
| Vibration | Vibration baseline | `mission.py --mode vibe` | Straight out-and-back passes at one or more PWMs on one surface. Logs payload vibration, tilt and speed, finds a rough patch along the pass, and reports on-patch and off-patch statistics. Saved to `~/amr_vibration/baselines/`. |
| Vibration | Set vibration thresholds | `vib_thresholds.py` | Turns the latest flat baseline and the rough runs made since then into the controller thresholds, saved to `~/amr_vibration.json`. |
| Drive | Manual drive | `manual_drive.py` | Arrow-key driving with a LiDAR guard. |

Older demos and sensor tools are folded under "Older demos & sensor tools".

## Safety behaviour, in every mode that drives

- **Front guard.** Forward motion stops if anything is within `--guard-m` (default 0.20 m) of the robot's front edge, in a corridor as wide as the robot. In Go to markers, walls already on the saved map do not count, so only new things (people) stop it.
- **Bump detection.** If the wheels stall (encoders below `--stall-cps`) while driving forward, the robot treats it as a collision with something the LiDAR cannot see, such as matt black or glass. It marks the obstacle on the map and backs off.
- **Dead-man.** The dashboard stops the run if the laptop stops checking in: after 2.5 s in the hand-driven modes, 20 s in the autonomous ones.
- **Firmware timeout.** The Nucleo stops the motors 0.5 s after the last command.

None of this is a safety-rated system. Run at low speed, someone watching, motor switch within reach.

## Vibration-aware speed (`vib.py`)

**The measure.** Payload IMU acceleration, high-pass 1 Hz, low-pass 45 Hz, RMS over 0.5 s (m/s^2). It uses the filter
from `software/vibration_aware_control/core.py`, widened from that file's 20 Hz to 45 Hz. On the robot, the cardboard
edges appear as short jolts whose energy is mostly above 20 Hz. The 1-20 Hz value is still logged as `rms20`.

**The speed law.** It is the same as `core.Controller.step`:
- the scale starts falling above `rms_enter`;
- it is lowest (`minimum_scale`) at `rms_full`;
- it recovers below `rms_release`;
- it falls at 2 /s and rises at 0.2 /s.

**Rough-spot memory.** Places where the payload felt rough ground are kept with the saved map, as `rough.json`. With
`--adaptive`, the robot slows down before reaching them on later runs.

## Offline checks (SIMULATED, not robot results)

`--simulate` runs any mode in the room in `sim_world.py`. The sim includes the LiDAR, camera, gyro, encoders and payload
vibration, with an optional rough patch (`--sim-rough patch`) and an obstacle the LiDAR cannot see (`--sim-black`).
Results from it are logged and labelled `_SIM`.
