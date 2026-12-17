# Relay offline lab

Open **Start-Relay-Simulation.command** on the lab Mac. The dashboard at
[127.0.0.1:8792](http://127.0.0.1:8792/) should say **Offline simulation**.
The simulator only listens on loopback and uses its own in-memory map.
It never opens a webcam, connects to the Pi, or sends motor commands.

## Repeating a lab trial

1. Select a December 16 layout and horizontal camera jitter of 0, 3 or 5 pixels.
2. Click **Scan 360°**. The robot starts facing ID 0. The camera sees IDs 0–3, yellow, cyan and pink in order. Seeing ID 0 again after pink closes the scan. The display counts that visual return as 360°.
3. Click **Pick cyan**, **Pick pink** or **Pick yellow**. Watch the simulated camera and axle trail. The robot turns in the scan direction, centers the requested color, approaches, seats the brick, lifts and stops. An ID button drives to the corresponding tag instead.
4. Check the reported axle depth and lateral error. **Reset lab** restores the starting pose and all bricks. Starting another scan also resets the trial. **Stop** interrupts a running action.

## Setup on a new machine

Use Python 3.10+ from the repository root. Install once while online.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install '.[vision]' pytest
```

Run locally once dependencies are installed. No network is required.

```sh
.venv/bin/python -m perception.relay_sim
```

For a terminal-only test, run all three picks with a fresh scan before each one.
The command exits with an error if a trial fails. The pytest suite includes optional
replay tests for private C270 frames stored locally in `perception/tests/data/carpet/`.

```sh
.venv/bin/python -m perception.relay_sim --check --layout 23:42 --noise 5
.venv/bin/python -m pytest -q tests/relay
```

## What the model measures

The three presets use rounded bearings and ranges from the 23:53, 23:42 and 23:36
scans. A synthetic 1280 × 720 camera projects upright 4 cm ArUco cards and
short-end-facing colored bricks onto a textured floor. OpenCV processes JPEG
frames through the shared scan, color acquisition, centering and PID modules.
The controller receives images and simulated odometry. Only the renderer and
final grip scorer use the true brick positions. Jitter is seeded, with the selected
value acting as the standard deviation in pixels.

The modeled base advances at 11 cm/s and turns at 33°/s. These are simulation
assumptions. The final 4.8 cm insertion follows the lab pickup calibration.
A simulated lift succeeds when the brick center is 13.15 ± 0.65 cm forward
of the axle and within 0.45 cm of the jaw centerline. These scoring tolerances
are estimates. The model omits contact forces, carpet slip, cable drag, power
loss, USB stalls and changes in lighting or reflections. Simulated success
alone cannot establish grip quality on the physical robot.
