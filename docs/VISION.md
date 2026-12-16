# Vision: camera on the Pi, detection on the laptop

The Raspberry Pi 3B+ only captures and compresses pictures. Every vision feature (ArUco
tags, block edges, anything added later) runs on the laptop, in the `vision/` package.
This mirrors the robot link in `docs/TCP_BRIDGE.md`: the laptop listens, the Pi connects.

**Status, 2026-12-11.**

- Passes offline: 15 tests, and a two-process run on one Windows laptop with a synthetic
  scene (15 frames/s, about 8 ms per frame including ArUco).
- Runs from the Pi: `tools/camera_link_test.py` passed with the Raspberry Pi 3B+
  **replaying a picture** over Wi-Fi through an SSH tunnel: 151 frames in 10 s
  (15.0 frames/s, 8.6 kB per frame), decoded and ArUco-detected on the laptop.
- **No picture from the real camera yet.** The Pi finds the HQ Camera (IMX477) and
  Picamera2 configures it, but no image data arrives ("Camera frontend has timed out",
  zero interrupts on the CSI receiver). See "Raspberry Pi setup" below. Frame rate,
  bandwidth and delay with real pictures are therefore unmeasured.
- The direct TCP path (`--laptop-ip`, no tunnel) has not been run from the Pi.
- Nothing consumes the detections yet: the planner and the pick-and-place logic do not
  read them.

## Data flow

```text
Raspberry Pi                                   laptop
------------                                   ------
camera -> rslk_camera_client.py == TCP :5002 ==> vision.FrameServer   (keeps newest frame)
          (capture, JPEG, send)                    -> vision.VisionPipeline (decode once)
                                                       -> vision/detectors/*.py
                                                           -> result dict per frame
                                                               -> service.latest() / subscribe()
                                                               -> /vision, /camera.mjpg (browser)
```

| Port | Direction | Carries | Doc |
|---|---|---|---|
| 5000 | laptop → Pi | drive and arm commands | `docs/TCP_BRIDGE.md` |
| 5001 | Pi → laptop | odometry and arm status lines | `docs/TCP_BRIDGE.md` |
| 5002 | Pi → laptop | camera frames | this file |

The camera has its own program and its own connection on purpose. `rslk_tcp_client.py`
stops the robot when its command connection drops; a camera fault must not be able to
disturb that, and the camera link cannot send anything toward the robot.

## Files

| Path | Runs on | What it is |
|---|---|---|
| `tools/rslk_camera_client.py` | Pi (or laptop for tests) | Capture → JPEG → TCP. Single file, copied to the Pi on its own. |
| `vision/protocol.py` | laptop | The 24-byte frame header. Standard library only. |
| `vision/receiver.py` | laptop | `FrameServer`: TCP listener, newest frame, link statistics. Standard library only. |
| `vision/pipeline.py` | laptop | `Frame`, `Detector`, `register`, and the loop that runs detectors. Needs OpenCV and NumPy. |
| `vision/detectors/` | laptop | **One file per feature.** `aruco.py` is the first. |
| `vision/__init__.py` | laptop | `VisionService`: server + pipeline in one object. |
| `vision/web.py` | laptop | `/camera.mjpg`, `/camera.jpg`, `/vision` for any HTTP handler. |
| `vision/__main__.py` | laptop | `python -m vision`: run vision without the planner. |
| `tools/camera_link_test.py` | laptop | **Live test with the Pi**: starts the client over SSH, measures the stream, prints PASS or FAIL. |
| `tests/test_vision_link.py` | laptop, CI | Transport and link-test logic (always) and detector tests (skipped without OpenCV). |

`hitl_sim.py` starts a `VisionService` on `--camera-port` (default 5002) and shows a
camera panel in its page. `--no-vision` turns that off; `--detectors a,b` picks a subset.

## Run it

Laptop dependencies: `pip install opencv-contrib-python numpy` (the `vision` extra in
`pyproject.toml`). Without them frames are still received and shown, but no detector runs.

One computer, no camera:

```sh
python -m vision                              # terminal 1; viewer at http://127.0.0.1:8766
python tools/rslk_camera_client.py --demo     # terminal 2; synthetic tag + moving red block
```

Other sources for the client, useful while writing a detector: `--source webcam`,
`--source 1` (webcam number), `--source picture.jpg`, `--source folder/` (replayed in a
loop). All of them go through the real TCP path.

With the Raspberry Pi:

```sh
# laptop (either one; hitl_sim.py needs the planner environment, python -m vision does not)
python hitl_sim.py --tcp-host 0.0.0.0
python -m vision --tcp-host 0.0.0.0

# once: copy the client and install its dependency on the Pi
scp tools/rslk_camera_client.py USER@PI_ADDRESS:
ssh USER@PI_ADDRESS 'sudo apt install -y --no-install-recommends python3-picamera2'

# Pi, next to rslk_tcp_client.py (two separate processes)
python3 rslk_camera_client.py --host LAPTOP_IP --verbose
```

The Pi does not need OpenCV: frames are compressed with `simplejpeg`, which comes with
`python3-picamera2` (OpenCV is used only if `simplejpeg` is missing).

Allow TCP 5002 through the laptop firewall. The stream has no authentication or
encryption; use a trusted network, as with ports 5000 and 5001.

### Test the link with the Pi

One command on the laptop, from the repository root:

```sh
python tools/camera_link_test.py --pi USER@PI_ADDRESS            # 10 s test, PASS or FAIL
python tools/camera_link_test.py --pi USER@PI_ADDRESS --view     # then keep the live view open
```

It starts the receiver and the detectors here, sends the current
`tools/rslk_camera_client.py` to the Pi's `python3` over SSH (nothing is copied or left
running there), and reports frame rate, frame size, bandwidth, picture size, each
detector's result and a saved snapshot. The exit code is 0 on PASS.

- By default the frames return through an **SSH reverse tunnel**, so the test works on
  networks where the Pi cannot open a connection to the laptop (campus Wi-Fi, a firewall).
  The tunnel costs some frame rate. `--laptop-ip ADDRESS` makes the Pi connect straight
  to the laptop, which is the path the demo uses.
- `--source /path/on/pi/picture.jpg` replays a picture instead of the camera. It tests
  the Pi, the network and the laptop side without a working camera.
- "No Pi camera found" from the Pi means libcamera sees no sensor. Check the ribbon
  cable (power off first) and reboot; `sudo vcgencmd get_camera` should say `detected=1`.
- The delay figure compares the Pi's clock with the laptop's and is printed only when
  they agree to within 2 s.
- Without `--pi` the test only listens; start the client on the Pi yourself.

### Raspberry Pi setup (as found on 2026-12-11)

The team's Pi 3B+ runs Ubuntu 26.10 with Python 3.14, not Raspberry Pi OS. What it took,
and what to check on a rebuilt card:

- `sudo apt install -y --no-install-recommends python3-picamera2 libcamera-ipa`.
  `libcamera-ipa` holds the sensor tuning files and is only a "recommended" package, so
  it has to be named. With the desktop running the Pi has under 100 MB free and no swap,
  and this install froze it; stop the desktop or add swap first.
- Camera auto-detect did not find the HQ Camera. `/boot/firmware/config.txt` now has
  `camera_auto_detect=0` and `dtoverlay=imx477` (original kept beside it as
  `config.txt.before-imx477`). After that the kernel logs `Device found is imx477`.
- The user must be in the `video` group to open the camera over SSH
  (`sudo usermod -aG video USER`). A desktop login grants access only while it lasts.
- The desktop and the camera share 128 MB of contiguous graphics memory (CMA) and the
  desktop leaves only a few MB of it. The Pi now boots to a text console
  (`systemctl set-default multi-user.target`); `sudo systemctl start lightdm` starts the
  desktop by hand, `set-default graphical.target` restores the old behaviour.
- The ribbon goes in the connector marked CAMERA (not DISPLAY), contacts toward the HDMI
  port.
- Open problem: the sensor answers on I2C but sends no image data, also with the desktop
  stopped and a valid 2028 x 1520 mode. `grep unicam /proc/interrupts` stays at 0 and
  the receiver driver's debug log shows it starting with 2 data lanes and then nothing.
  Tried without effect: reseating the ribbon at both ends, unloading the old
  `bcm2835_v4l2` module. Not yet tried: another ribbon, another camera, or Raspberry Pi
  OS on a spare SD card (`rpicam-hello`), which would tell a hardware fault from a
  problem in Ubuntu 26.10's camera driver (kernel 7.3.0-1004-raspi, libcamera 0.7.0).

Client options: `--width 640 --height 480 --fps 15 --quality 80` (defaults),
`--auto-exposure` (by default exposure and white balance are locked 1.5 s after start so
colors do not drift), `--verbose` (frame rate, kB per frame and Mbit/s every 5 s),
`--give-up-after SECONDS` (exit when no laptop answers for that long; default is to
retry forever).

## Add a feature

Create `vision/detectors/<your_feature>.py`. Nothing else has to change: the file is
imported automatically, the detector runs on every frame, its result appears under its
name in the result dict, in `/vision`, and in both browser views.

```python
import cv2
import numpy as np

from vision import Detector, register


@register
class BlockEdges(Detector):
    name = "block_edges"        # key in the results; also the --detectors name
    order = 50                  # optional; lower runs first (aruco is 10, default 100)

    def setup(self, config):    # optional; once, before the first frame
        self.low = config.get("canny_low", 50)
        self.high = config.get("canny_high", 150)

    def process(self, frame):   # required; once per frame
        edges = cv2.Canny(frame.gray, self.low, self.high)
        contours, _ = cv2.findContours(edges, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return None
        box = cv2.boxPoints(cv2.minAreaRect(max(contours, key=cv2.contourArea)))
        return {"corners_px": [[round(float(u), 1), round(float(v), 1)] for u, v in box]}

    def annotate(self, image, result):   # optional; draw on the live view
        quad = np.array(result["corners_px"], np.int32).reshape(-1, 1, 2)
        cv2.polylines(image, [quad], True, (255, 0, 255), 2)
```

That example is only an illustration of the interface, not a tuned block detector.

The contract:

- `frame.image` is BGR `uint8`, height × width × 3. Do not modify it; other detectors
  share it. `frame.gray` is the grayscale picture, converted once and shared.
  `frame.width`, `frame.height`, `frame.index` (laptop counter), `frame.seq` (Pi counter),
  `frame.t_capture` (Pi wall clock, seconds) are also available.
- `frame.results` holds the results of detectors that already ran on this frame, so a
  later detector can use an earlier one: `frame.results.get("aruco")`.
- `process` returns something `json.dumps` accepts (dicts, lists, numbers, strings), or
  `None` when nothing was found. Convert NumPy values with `float()` / `int()`.
- Put units in key names: `u_px`, `v_px`, `x_cm`, `angle_deg`. Pixels are `u` right,
  `v` down, origin top-left. Anything in the robot frame uses the convention in
  `AGENTS.md` (X forward, Y left, cm).
- An exception in `process` is caught: that detector's result becomes `None`, the
  message goes to `errors[name]`, and the other detectors still run.
- Detectors run one after another on one thread, on the newest frame only. If they take
  longer than a frame period, frames are skipped rather than queued. `timing_ms` shows
  what each one costs.
- A file whose name starts with `_` is not loaded.

Settings: `setup(config)` receives the detector's entry from `vision/config.json`
(optional file, `{"block_edges": {"canny_low": 40}}`), or `{}`.

Check that it is found and try it:

```sh
python -m vision --list
python -m vision --detectors block_edges
python tools/rslk_camera_client.py --source my_test_pictures/
```

Add a test next to `DetectorTests` in `tests/test_vision_link.py`: build a picture with a
known answer, call `process`, compare.

## Use the results

```python
service = vision.VisionService(host="0.0.0.0").start()
service.latest()                 # newest result dict, or None
service.detection("aruco")       # one detector's newest result, or None
service.subscribe(callback)      # callback(result) after every frame, on the vision thread
```

In `hitl_sim.py` the service is the module global `VISION` (it is `None` with
`--no-vision`). Result of one frame:

```json
{"type": "vision", "frame_index": 115, "seq": 114, "t_capture_s": 1797031234.51,
 "width_px": 640, "height_px": 480, "fps": 15.1, "process_ms": 8.26,
 "timing_ms": {"aruco": 4.69},
 "detections": {"aruco": {"tags": [{"id": 7, "u_px": 503.5, "v_px": 119.5, "side_px": 95.9,
                                    "corners_px": [[455.6, 71.6], [551.4, 71.6], [551.4, 167.4], [455.6, 167.4]]}]}},
 "errors": {}}
```

`aruco` is `null` when no tag is visible. `t_capture_s` is the Pi's clock; the two clocks
are not synchronized, so do not subtract it from laptop time to get a delay.

## Wire format

Each frame is a 24-byte big-endian header followed by the JPEG:

| Offset | Size | Field | Value |
|---|---|---|---|
| 0 | 4 | magic | `RCAM` |
| 4 | 1 | version | 1 |
| 5 | 1 | format | 1 = JPEG |
| 6 | 2 | reserved | 0 |
| 8 | 4 | seq | frame counter on the Pi; restarts with the client |
| 12 | 8 | t_capture | Pi wall clock, seconds, float64 |
| 20 | 4 | length | payload bytes; at most 8 MiB |

The constants live in `vision/protocol.py` and are repeated in
`tools/rslk_camera_client.py` (it must stay a single file). A test compares them; change
both together and bump the version.

## Why it is built this way

- **Nothing queues.** The Pi captures the next frame only after the previous one went to
  the socket, with a 128 kB send buffer, so a slow link lowers the frame rate instead of
  adding delay. The laptop keeps one frame; a slow detector skips frames.
- **One decode, one grayscale conversion** per frame, shared by all detectors.
- **The live view is encoded only while a browser is watching**, and once per frame.
- **JPEG at 640 × 480, quality 80.** The synthetic scene is about 8.5 kB per frame
  (1 Mbit/s at 15 frames/s); real pictures will be larger. Bandwidth and Pi CPU use on
  the real camera have not been measured.

## Not done

- A picture from the HQ Camera: blocked on the open problem in "Raspberry Pi setup".
  When it works, run `tools/camera_link_test.py` and record the frame rate here.
- Camera calibration and the mount measurements (height, pitch, forward offset), so
  pixels can become centimeters in the robot frame. `perception/perception.py` on `main`
  has `calibrate`, the floor projection and tag pose code to borrow.
- Using detections: aligning to the block before `P`, identifying the minifigure,
  correcting odometry from landmark tags.
- Color learning. `perception/perception.py` on `main` has a taught-color model that can
  be moved into a detector.
