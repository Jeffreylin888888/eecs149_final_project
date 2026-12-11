# Perception: LEGO bricks by color, minifigures and landmarks by ArUco tag

Runs on the Raspberry Pi 3B+ with the Raspberry Pi High Quality Camera and a 6 mm CS-mount lens.
For each camera frame it reports:

- every brick of a learned color: color, pixel position, angle, and floor position in cm;
- every minifigure, found by the ArUco tag on the card behind it: name, distance, position;
- every landmark tag at a known map position, and the robot's map pose computed from it;
- the requested brick (`--want red`), with its pixel offset from the point where the gripper grabs.

The robot learns colors from examples (`teach`), so any set of distinct brick colors works.

Status: tested on synthetic pictures only (27/27 checks, see Tests). The real camera has not been
tested yet; the lens arrives Dec 5. The Picamera2 code path has never run.

## Files

| File | What it is |
|---|---|
| `perception.py` | the program (commands below) |
| `make_targets.py` | writes the printable PDFs in `targets/` |
| `targets/minifigure_tags.pdf` | tags 0-5 on tall cards, one per minifigure |
| `targets/landmark_tags.pdf` | tags 10-15, for fixed places in the arena |
| `targets/checkerboard_9x6_25mm.pdf` | camera calibration board |
| `figures.json` | tag id -> minifigure name; landmark map positions |
| `colors.json`, `calib.json` | written by `teach` and `calibrate` |
| `tests/run_synthetic_tests.py` | tests without a camera |

## Setup

### Run the four-recipient delivery simulation first

From the repository root, in a Python virtual environment:

```bash
python -m pip install -e '.[vision]'
python perception/simulate_deliveries.py --output work/delivery-vision
```

This runs the existing `Perception.process` detector on independently generated
camera images: recipient IDs **0, 1, 2, 3** and **red, green, blue** bricks.
It saves raw and annotated PNGs, a machine-readable `results.json`, and a separate
`synthetic-model/` directory. It never opens the camera, sends movement commands,
or changes your real learned colors. Exit status is nonzero if any scenario fails.

The 11 scenarios cover normal/dim/bright light, 90-degree tag rotation, perspective,
mild blur, noise and shifted bricks, a missing blue brick, a missing recipient tag,
an unassigned tag, and an empty scene. Assertions check exact object identities and
counts, recipient names, center errors within 6 pixels, and selection (or absence)
of the requested color. Colored shirts and simple distractors must not become cargo.
Use `--seed INTEGER` to repeat with another noise sample.

The four delivery pages generated for this project have **150 mm black marker
squares**, using `DICT_4X4_50`. This demo's generated `figures.json` therefore sets
`tag_size_cm` to **15.0**. The original `targets/` cards and the default
`perception/figures.json` use **4.0 cm**. When using the 150 mm delivery pages on the
robot, set the actual data directory's `tag_size_cm` to 15.0 and map IDs 0-3 to the
four recipients. Measure the printed black square after printing at Actual Size.
Tag recognition works with either size, but an incorrect size corrupts range estimates.

This is image-level simulation, not a real camera or physical delivery test. The
model learns from synthetic color examples, so teach the real bricks again under
demo lighting. Tag range fields in this demo use assumed camera intrinsics and
are not validated metric measurements. Navigation, pickup, delivery routing,
occlusion recovery, and performance on the Raspberry Pi remain hardware checks.

### Three-DOF final-approach simulation

For the **EE149 three-DOF lift / tilt / gripper arm**, the base supplies the missing
wrist-yaw alignment. Run the separate final-approach simulation from the repo root:

```bash
python -m eecs149_robot.alignment_demo --output work/grasp-alignment
python -m unittest discover -s tests -p 'test_grasp_alignment.py' -v
```

`eecs149_robot/grasp_alignment.py` selects one of four equivalent cube faces,
approaches a staging point, turns squarely toward that face, advances to the grasp
position, and commands zero wheel velocity for a settling interval before returning
`ready=True`. Lost/stale/wrong-color observations, a moved target, or an incompatible
base footprint revoke readiness and return zero commands. The caller must pass the
current observation every update; a hardware command watchdog is still required.

This is **a separate geometric control simulation**, not an end-to-end camera-to-arm
test. Its cube position/orientation is explicitly supplied by the simulator. The
20 cm reach, 6 cm base radius, 14 cm wheel track and 4.5 cm cube are test fixtures,
not physical measurements. It checks clearance from the target cube only and assumes
an otherwise empty staging area. The demo saves PNG frames and a numerical trace.
No servo command, physical pickup, or placement occurs.

Before joining this to the real robot: calibrate the camera-to-base transform,
recover the cube's floor-plane position and face orientation, measure arm reach and
base dimensions, and verify the lift/tilt/gripper poses. `angle_deg` in a color
detection is an **image-space** angle and cannot be used directly as floor yaw.
A square's face orientations are equivalent modulo 90 degrees; a single color
centroid cannot supply that orientation. Grasping also needs wheel-stop feedback
and a physical grasp-success check. The existing MSP432 serial controls do not by
themselves provide a TurtleBot base driver or connect this controller to hardware.

### Camera setup

1. Lens: unscrew the C-CS adapter ring from the HQ Camera (the 6 mm lens is CS-mount), then screw the lens in.
2. Ribbon: on the Pi 3B+ the silver contacts face the HDMI port.
3. Power: 5.1 V, 2.5 A or more on micro-USB. If the red PWR LED goes off, the supply is too weak.
4. Software (Raspberry Pi OS Bookworm): `sudo apt install -y python3-opencv python3-picamera2`
   (OpenCV 4.6; both the old 4.6 and the new 4.7+ ArUco APIs are handled).
5. Print the PDFs at 100 % ("Actual size"). Check the 100 mm bar with a ruler. Glue onto foam board.
   Stand each minifigure right in front of its card; the whole tag must stay visible above its head.

## Steps

Run these on the Pi from this folder. Without a screen, the live view is at `http://<pi-address>:8000`.

```bash
python3 perception.py check
```
Checks frame rate, brightness and sharpness, and saves `check.jpg`.

```bash
python3 perception.py run
```
Turn the lens focus ring until the `sharpness` number on the live view is highest. Then lock the ring.

```bash
python3 perception.py teach red
```
Hold one red brick so it fills the white box, then press Enter. Repeat for each color. Teach under the
demo lighting. A warning means two colors look alike under this light.

```bash
python3 perception.py run --want red
```
Shows every brick with its color, every tag, and circles the red target.

```bash
python3 perception.py calibrate
```
Optional, for accurate distances. Hold the checkerboard in about 20 positions and tilts; views are
captured automatically. Without it, distances come from the lens's nominal field of view.

On the robot, give the camera mount so positions come out in the robot frame
(X forward, Y left, origin under the robot's turning center):

```bash
python3 perception.py run --want red --json --cam-height-cm 15 --cam-pitch-deg 20 --cam-forward-cm 5
```

`--cam-pitch-deg` is the downward tilt. At 15 cm height, 30 degrees hides tags farther than about 40 cm
(they leave the top of the picture); 20 degrees sees the floor from about 17 cm out and keeps tags in view.

Other commands: `colors` (list), `colors --forget red`, `colors --reset`. `--source` also accepts a
webcam number, a picture, or a folder of pictures.

## Landmarks

Put each landmark card upright at a fixed place, measure its center on the map and the direction its
printed face looks (degrees, counterclockwise from the map's x axis), and add it to `figures.json`:

```json
"landmarks": {"10": {"x_cm": 100.0, "y_cm": 50.0, "facing_deg": 180.0}}
```

When a known landmark is within 48 cm (12 tag widths), the output contains the robot's map pose from it
(`pose`, from the nearest such tag). Farther away a 4 cm tag's mirror-image pose can win and flip the
heading, so no pose is given.

## Output

With `--json`, one line per frame (shortened here; real output from the synthetic test scene):

```json
{"t": 1796371361.05, "frame": 1, "fps": 0.0,
 "bricks": [{"color": "red", "u": 201.7, "v": 336.7, "area_px": 973, "angle_deg": 0.0,
             "x_cm": 31.9, "y_cm": 6.0, "dist_cm": 32.4, "bearing_deg": 10.6}],
 "figures": [{"id": 1, "name": "Emmet", "u": 500.4, "v": 130.0, "range_cm": 42.7,
              "x_cm": 45.3, "y_cm": -12.1, "dist_cm": 46.9, "bearing_deg": -14.9}],
 "landmarks": [{"id": 10, "u": 280.8, "v": 142.1, "range_cm": 36.5, "x_cm": 40.7, "y_cm": 2.4,
                "robot_pose": {"x_cm": 60.2, "y_cm": 41.0, "heading_deg": 9.4}}],
 "pose": {"x_cm": 60.2, "y_cm": 41.0, "heading_deg": 9.4, "from_tag": 10, "from_range_cm": 36.5},
 "target": {"color": "red", "u": 201.7, "v": 336.7, "x_cm": 31.9, "y_cm": 6.0, "dx_px": -118.3, "dy_px": -47.3}}
```

`u, v` are pixels. `bearing_deg` is positive to the left. `dx_px, dy_px` is the target's offset from
the grab point (`--grab-px U V`, default: center column, 80 % down): turn and drive until it is near zero.
Without `--cam-height-cm`, only pixels and tag `range_cm` are given.

## How it works

- Colors: each taught color is a Gaussian over lightness and the Lab color axes divided by lightness,
  so dimmer or brighter light moves only lightness. Every pixel is labeled through a 64x64x64 lookup
  table. Blobs that are not brick-shaped (fill < 55 % of their box, or longer than 4.5:1) are dropped.
  Colors that differ only in brightness (dark vs light blue, brown vs orange) cannot be told apart.
- Minifigure clothes: colored blobs directly below a minifigure tag are ignored, so a red shirt is not
  a red brick.
- Exposure and white balance are locked after 1.5 s, so colors do not drift while the robot moves.
- Tags: ArUco `DICT_4X4_50`, 4 cm. Pose by `solvePnP` (IPPE square); of the two mirror-image poses,
  the upright one is kept.
- Floor positions: the pixel's ray is intersected with the floor using the mount height and tilt.

## Tests

```bash
python3 tests/run_synthetic_tests.py
```

Draws pictures with known answers and runs the real commands on them. Results on 2026-12-04
(OpenCV 4.13, laptop):

| Check | Result |
|---|---|
| printed tags and checkerboard | 12 tags found, sides 39.94-40.03 mm; squares 25.06 mm |
| 6 bricks, 4 colors, a tagged minifigure in a red shirt | 6/6 right color, 0 extra, shirt ignored; center error <= 2.3 px, angle error <= 1.3 deg |
| same at 55 %, 72 % and 108 % light | 6/6 each |
| floor brick / minifigure / landmark position (camera 15 cm, 20 deg) | errors 0.1 / 0.3 / 0.0 cm |
| robot pose from a landmark, 20 views at 30-48 cm, tag turned -35..40 deg | worst 2.6 cm, 3.1 deg over 3 seeds |
| landmarks 60-100 cm away | no pose given |
| `calibrate` on 16 checkerboard views | fx 579-581 vs 580 true |
| OpenCV 4.6 ArUco API (emulated), browser view, busy port | pass |

Speed: 3.9 ms per 640x480 frame on one laptop core. A Pi 3B+ is roughly 8-15x slower, so about
17-30 frames/s is expected; not yet measured.

### Laptop camera with conservative RGB brick filters

Run `python perception/laptop_camera.py --data work/laptop-live`, then open
http://127.0.0.1:8765 and start the camera. This view uses `BrickColorModel`
with fixed vivid red/green/blue hue limits, compact convex quadrilateral
silhouettes, size limits, and rejection of objects cut off by the image border.
Teaching is optional and requires at least 90% of the center box to match the
chosen color; it only narrows the hue window. Old unvalidated color samples are
preserved but ignored; new samples use `validated-brick-colors.json`.

These are **brick candidates**, not semantic object identification. A similarly
colored rectangular background object may still pass. Pale, tiny, occluded or
strongly perspective-distorted bricks may be rejected. Validate with the actual
bricks and lighting before enabling any robot motion. ArUco detection is unchanged.
Run `python perception/tests/test_brick_colors.py` for the RGB filter regressions.

The laptop view now uses `cube_faces.py` to fit a visible face, splitting bright
and shaded regions when possible. It reports four ordered face corners, each
edge's image angle and gradient support, and an image angle modulo 90 degrees.
Inference is normalized to 640 pixels wide. Brightness does not prove a face is
the top; hidden edges and 3D yaw are not inferred. `robot_pose_valid` remains false.
Metric pickup requires cube dimensions, camera intrinsics, camera-to-base
calibration, and validation of the selected physical face. The live view does
not send motor commands. Similar-colored rectangular distractors remain possible.
