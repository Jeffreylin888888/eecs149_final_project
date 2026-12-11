# EECS149 MSP432 motor and robot-arm repository

Standalone MSP432P401R / TI-RSLK MAX firmware, based on the Lab12_Motors and RobotArm examples linked from TI's `sekp166.pdf`. The Mac builds and offline tests pass. **Control firmware is flashed and verified; both wheels turned individually and stopped, physically confirmed by the user on 2026-11-06.** LED programming/blinking was previously confirmed. Arm operation remains uncalibrated and untested.

Connecting USB does not automatically start the robot. Motors need the chassis battery supply. Arm operation needs a verified servo supply, wiring and measured pulse limits. The application starts disarmed and requires a fresh S1 press/release with a live host connection. S2, any bump, host timeout, and reset stop outputs.

## Included implementations

- LED blink and individual left/right wheel diagnostic firmware.
- Lab12 forward/backward/left/right patterns, limited to 20% duty for 200 ms each.
- Signed motor PWM, 1 ms stop monitoring, independent motor command expiry, watchdog.
- Encoder capture, bounded distance/turn control, stall/timeout detection.
- Three 50 Hz servo outputs, frame-boundary updates, per-joint limits and slew rates.
- Optional ADC feedback for all three arm channels.
- Serial manual joint control, five calibrated poses, wave and pick/drop/return recipe execution.
- Strict command parsing, physical arming, host heartbeat, fault reporting.
- Original Python planning/simulation retained. It is **not automatically connected to physical navigation**.

`reference/tirslk/` contains unchanged upstream examples and license notices; their original exercise blanks are reference material, not compiled application code. This repository implements the relevant motor/arm behavior in `firmware/msp432/`, not all other labs in the ZIP. The OLED menu is replaced with Mac serial control. Old Buckler firmware and documents are historical only.

## Keyboard teleoperation

Double-click **`Start-Teleop.command`**, or run `.venv/bin/python tools/robot_teleop.py`.
Click **Enable controls**, press/release board **S1**, then hold **WASD or arrow keys**. Release to stop; **Space/Escape** stops and disarms. Switching away from the panel also stops it. Default speed is 20%. The currently installed firmware works with this panel; no reflash needed.

See [teleop controls and setup](docs/TELEOP.md). Keep the launcher running and use only one serial controller at a time.

## Build and test

From this repository:

```sh
bash tools/setup_msp432.sh
bash tools/build_msp432.sh
python3 -m unittest discover -s tests -v
python3 -m eecs149_robot demo
```

Requires Arm GNU Embedded GCC, OpenOCD, Python 3.10+, and TI SimpleLink MSP432P4 SDK 3.40.01.02. These are already installed on the current Mac. The local SDK symlink reuses the original project's SDK; a clean checkout uses `setup_msp432.sh` to download it. The SDK is not redistributed.

Build outputs: `firmware/msp432/build/{led,wheels,control}.elf` and `.bin`. **Never flash `control-fixture.elf`: its calibration is synthetic test data.** The upload helper only accepts the three real targets.

## Repeat a wheel test

Keep chassis power off while checking mounting and connections. Remove the LaunchPad 5V jumper before chassis mounting; verify aligned sockets, common ground, supply polarity, and loose wires. Use the confirmed six 1.2 V NiMH cells; support wheels clear of the surface and keep servos disconnected for wheel testing.

After target/overwrite confirmation and physical checks, upload with:

```sh
bash tools/flash_msp432.sh control --confirmed-target-and-overwrite --confirmed-chassis-safe-wheels-lifted
```

This backs up main flash twice, compares the copies, verifies device identity, programs only the required flash sectors and verifies the new image. It replaces the previous application. The control image was uploaded and verified during the 2026-11-06 reconnect session.

Install the optional serial dependency in a virtual environment, then list ports:

```sh
python3 -m venv .venv
.venv/bin/pip install -e '.[serial]'
.venv/bin/python -m serial.tools.list_ports -v
```

Use the XDS110 application/backchannel port (not its auxiliary data port):

```sh
.venv/bin/python tools/robot_control.py --port /dev/cu.YOUR_XDS110_PORT status
.venv/bin/python tools/robot_control.py --port /dev/cu.YOUR_XDS110_PORT pwm 20 0 200
.venv/bin/python tools/robot_control.py --port /dev/cu.YOUR_XDS110_PORT pwm 0 20 200
.venv/bin/python tools/robot_control.py --port /dev/cu.YOUR_XDS110_PORT lab12
```

Each motion command asks for physical S1 arming. Blue RGB = disarmed, green = armed, red = fault. Both motor responses and stopping are confirmed with wheels lifted. Forward/reverse direction and loaded driving still need observation before ground driving. `status` reports raw encoder counts and fault bits. See [control protocol and calibration](docs/CONTROL.md).

## Arm and closed-loop drive

Defaults deliberately disable servo output, ADC feedback, and encoder-controlled movement until calibrated in `firmware/msp432/src/control/config.h`. Manual bounded wheel PWM is available. No invented servo positions are included.

After verified physical calibration, rebuild/reflash and use `servo CHANNEL MICROSECONDS`, `pose INDEX`, `move LEFT_TICKS RIGHT_TICKS TIMEOUT_MS`, or `recipe config/wave.json` / `recipe config/pick-drop-return.json`. Recipes remain disabled until their measured parameters and `calibrated` flag are set. Successful pulse completion is not proof of joint motion or a grasp; the pick/drop recipe also checks a measured grip-feedback range.

See [test evidence](docs/TEST_RESULTS.md), [hardware setup](docs/HARDWARE_SETUP.md), and [upstream provenance](reference/PROVENANCE.md). LED source: `firmware/msp432/src/main.c` with `WHEEL_TEST=0`.

## Additional TI-RSLK lab projects

The [saahu27/TI-RSLK reference snapshot](reference/ti-rslk-saahu27/UPSTREAM.md) adds 52 lab and example projects alongside this repository's robot application. It includes the fork's completed motor-driver exercises, CCS project files, shared libraries, and upstream documentation, pinned to commit `aba15495d8057eb3378c277bf707a7cabdfb3c03`.

Open the [import guide](reference/ti-rslk-saahu27/UPSTREAM.md) for CCS setup, licensing, and the exact import scope. These are upstream reference projects; the active firmware remains under `firmware/msp432/`. The original selected references remain under `reference/tirslk/`.

## Camera-based cube alignment in the existing simulator

Accelerated replay of the actual simulator output:

![RGB cube alignment and gated pickup](docs/vision-pickup.gif)

```sh
python -m pip install -e '.[vision]'
python -m eecs149_robot vision-demo --seed 149 --output work/vision-pickup
```

The existing `RobotSimulator` planner maps medicine/food/water to red/green/blue
cubes. At each `PICK`, a gate runs the same color and face-corner detector used
by the laptop camera on rendered onboard-camera pixels. Known simulated camera
calibration converts the top-face corners to a metric cube pose. A differential-
drive controller aligns the base and parallel gripper jaws, waits for stable
alignment at rest, then simulates lowering, closing and lifting. The existing
mock-arm pickup and delivery plan continue only after this gate succeeds.

Results and per-frame measurements are saved to `results.json` and `final.png`.
Install Pillow (`python -m pip install Pillow`) to also generate an animated
`alignment-pickup.gif`; otherwise numbered PNG frames are written.

The fixture assumes 45 mm cubes, 200 mm grasp reach, 60 mm base radius, a camera
280 mm high and tilted down 40 degrees, and ideal odometry. It checks geometry
and sequencing, **not friction, contact forces, arm linkage dynamics, real servo
calibration, or arbitrary obstacle avoidance**. The mock lift attaches the cube
kinematically; it is not evidence of a physical grasp. Grid navigation is still
discrete; continuous camera feedback is exercised locally at each pickup.
Camera loss, stale observations and invalid face geometry prevent pickup.
Unchanged `python -m eecs149_robot demo` retains its original mock behavior.

Regression tests: `python perception/tests/test_vision_pickup.py` and
`python -m unittest discover -s tests`. No robot connection is made.

### Randomized recipient tags and permitted drop squares

The vision demo now includes four upright **DICT_4X4_50 tags, IDs 0–3** for
Alice, Bob, Eve and Dana (Persons 1–4). Their distinct free grid cells, metric
positions and orientations are randomized. Omit `--seed` for a new layout each
run, or supply a seed to reproduce one. `layout.png` and `results.json` record it.
The replay serves all four recipients; medicine/red is picked twice.

At each existing `DROP` action, a second vision gate reads the required marker
from camera pixels, estimates its metric pose and the square in front of it,
and aligns the base **toward that tag**, rather than allowing quarter-turn
symmetry as with cube pickup. Release requires fresh detection of the correct ID,
a stationary settled base, and all four brick corners inside the permitted
square with a 5 mm margin. Wrong IDs, loss of the marker and unverified drop
alignment block the simulator's `place()` action.

Simulation dimensions: 150 mm marker, marker center 90 mm above ground, 100 mm
square zone centered 140 mm in front of the marker. The fixed simulated camera
uses fx=fy=400 px at 640x480 (about 77 degrees horizontal field of view), 280 mm
height and 40-degree downward tilt. This wider field keeps the full card visible
through the tested pickup and delivery approaches. These are **fixture values**,
not measurements of the real robot. Local placement uses ideal odometry and a
mock arm; navigation between grid cells remains discrete. Carried-arm occlusion
and physical release/contact dynamics are not modeled.

Tests: `python perception/tests/test_tag_delivery.py` covers randomized layout
constraints, all four decoded IDs, face-on release, full-footprint containment,
and lost/wrong-ID refusal. CI uploads the complete replay and traces.
