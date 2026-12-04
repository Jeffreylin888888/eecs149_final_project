"""Synthetic tests for perception.py and make_targets.py: no camera needed, about 30 s.

  python3 tests/run_synthetic_tests.py      (from the perception folder; any OpenCV 4.6+)

Draws pictures of bricks, a minifigure, tags and a checkerboard with known positions, runs the real
commands on them, and checks the answers. Pictures land in a temporary folder (printed at the end).
"""
import json
import math
import os
import re
import subprocess
import sys
import tempfile
import types

import cv2
import numpy as np

SRC = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, SRC)
import perception as P  # noqa: E402

OUT = tempfile.mkdtemp(prefix='perception_test_')
os.makedirs(OUT, exist_ok=True)
rng = np.random.default_rng(1)
results = []
_A = cv2.aruco
_D = _A.getPredefinedDictionary(_A.DICT_4X4_50)


def marker(tid, side):
    return _A.generateImageMarker(_D, tid, side) if hasattr(_A, 'generateImageMarker') else _A.drawMarker(_D, tid, side)


def check(name, ok, info=''):
    results.append((name, bool(ok)))
    print(('PASS ' if ok else 'FAIL ') + name + (f'  [{info}]' if info else ''))


# ------------------------------------------------------------------ 1. printed targets
def raster_pdf(path, dpi=150):
    data = open(path, 'rb').read().decode('latin-1')
    w, h = map(float, re.search(r'/MediaBox \[0 0 ([\d.]+) ([\d.]+)\]', data).groups())
    s = dpi / 72
    img = np.full((int(round(h * s)), int(round(w * s))), 255, np.uint8)
    for g, x, y, rw, rh in re.findall(r'([\d.]+) g ([\d.-]+) ([\d.-]+) ([\d.-]+) ([\d.-]+) re f', data):
        g, x, y, rw, rh = map(float, (g, x, y, rw, rh))
        x0, x1 = int(round(x * s)), int(round((x + rw) * s))
        y0, y1 = int(round((h - y - rh) * s)), int(round((h - y) * s))
        img[y0:y1, x0:x1] = int(g * 255)
    return img


subprocess.run([sys.executable, os.path.join(SRC, 'make_targets.py'), os.path.join(OUT, 'targets')], check=True)
for fname, want_ids in (('minifigure_tags.pdf', list(range(6))), ('landmark_tags.pdf', list(range(10, 16)))):
    img = raster_pdf(os.path.join(OUT, 'targets', fname))
    found = P.TagFinder().detect(img)
    ids = sorted(t[0] for t in found)
    sides = [np.mean([np.linalg.norm(c[i] - c[(i + 1) % 4]) for i in range(4)]) * 25.4 / 150 for _, c in found]
    check(f'{fname}: tags {want_ids} found, 40 mm', ids == want_ids and all(abs(x - 40) < 0.4 for x in sides),
          f'ids {ids}, sides {min(sides):.2f}-{max(sides):.2f} mm')
img = raster_pdf(os.path.join(OUT, 'targets', 'checkerboard_9x6_25mm.pdf'))
ok, c = cv2.findChessboardCorners(img, (9, 6))
sq = np.median(np.linalg.norm(np.diff(c.reshape(6, 9, 2), axis=1), axis=2)) * 25.4 / 150 if ok else 0
check('checkerboard: 9x6 corners, 25 mm squares', ok and abs(sq - 25) < 0.3, f'{sq:.2f} mm')


# ------------------------------------------------------------------ 2. colors and bricks
COL = {'red': (35, 30, 195), 'blue': (175, 95, 25), 'yellow': (25, 200, 235), 'green': (50, 150, 40)}


def background(w=640, h=480, level=238):
    yy, xx = np.mgrid[0:h, 0:w]
    base = level - 18 * (xx / w) - 10 * (yy / h)  # uneven lamp
    img = np.dstack([base + 2, base, base - 3])
    return img


def finish(img, gain=1.0):
    img = img * gain + rng.normal(0, 3.0, img.shape)
    return np.clip(img, 0, 255).astype(np.uint8)


def brick(img, color, cx, cy, L, W, ang):
    box = cv2.boxPoints(((cx, cy), (L, W), ang)).astype(np.int32)
    cv2.fillPoly(img, [box], color)
    # lit top edge and a shadow side, like a real brick
    hi = tuple(min(255, int(c * 1.18)) for c in color)
    lo = tuple(int(c * 0.7) for c in color)
    cv2.line(img, tuple(box[1]), tuple(box[2]), hi, 2)
    cv2.line(img, tuple(box[3]), tuple(box[0]), lo, 2)
    return box


teach_dir = os.path.join(OUT, 'teach')
os.makedirs(teach_dir, exist_ok=True)
for name, col in COL.items():
    t = background()
    brick(t, col, 320, 240, 170, 140, 8)
    cv2.imwrite(os.path.join(teach_dir, f'{name}.png'), finish(t, gain=1.0))

data = tempfile.mkdtemp(prefix='percep_data_')


def cli(*args, **kw):
    r = subprocess.run([sys.executable, os.path.join(SRC, 'perception.py'), *args, '--data', data],
                       capture_output=True, text=True, timeout=kw.get('timeout', 120))
    return r.returncode, r.stdout + r.stderr


for name in COL:
    rc, out = cli('teach', name, '--source', os.path.join(teach_dir, f'{name}.png'))
    check(f'teach {name}', rc == 0 and f'Learned "{name}"' in out and 'WARNING' not in out, out.strip().splitlines()[0])
rc, out = cli('colors')
check('colors lists 4', rc == 0 and all(n in out for n in COL), out.replace('\n', ' | '))

# scene: 6 bricks + one minifigure (tag card with a figure in front, below the tag)
tag_img = marker(2, 60)
truth = [('red', 120, 330, 42, 21, 20), ('blue', 250, 380, 40, 20, -35), ('yellow', 520, 360, 44, 22, 70),
         ('green', 420, 420, 30, 30, 0), ('red', 560, 160, 30, 15, -10), ('blue', 90, 120, 42, 21, 45)]


def scene(gain=1.0, figure=True):
    s = background()
    for name, cx, cy, L, W, ang in truth:
        brick(s, COL[name], cx, cy, L, W, ang)
    if figure:
        x0, y0 = 300, 120
        cv2.rectangle(s, (x0 - 12, y0 - 10), (x0 + 72, y0 + 160), (232, 232, 232), -1)  # white card
        s[y0:y0 + 60, x0:x0 + 60] = np.dstack([tag_img] * 3)
        cv2.circle(s, (x0 + 30, y0 + 88), 12, COL['yellow'], -1)                 # head
        cv2.rectangle(s, (x0 + 14, y0 + 100), (x0 + 46, y0 + 128), COL['red'], -1)  # red torso
        cv2.rectangle(s, (x0 + 16, y0 + 128), (x0 + 44, y0 + 150), COL['blue'], -1)  # legs
    return finish(s, gain)


cv2.imwrite(os.path.join(OUT, 'scene.png'), scene())
cv2.imwrite(os.path.join(OUT, 'scene_dim.png'), scene(gain=0.72))
cv2.imwrite(os.path.join(OUT, 'scene_bright.png'), scene(gain=1.08))
cv2.imwrite(os.path.join(OUT, 'scene_dark.png'), scene(gain=0.55))
for fname in ('scene.png', 'scene_dim.png', 'scene_bright.png', 'scene_dark.png'):
    rc, out = cli('run', '--source', os.path.join(OUT, fname), '--view', 'none', '--json', '--want', 'red',
                  '--save', os.path.join(OUT, 'annotated_' + fname))
    res = json.loads([l for l in out.splitlines() if l.startswith('{')][0]) if rc == 0 else {'bricks': []}
    got = res['bricks']
    matched, errs, angs = 0, [], []
    for name, cx, cy, L, W, ang in truth:
        m = [b for b in got if b['color'] == name and math.hypot(b['u'] - cx, b['v'] - cy) < 6]
        if m:
            matched += 1
            errs.append(math.hypot(m[0]['u'] - cx, m[0]['v'] - cy))
            if L / W > 1.5:
                a_true = (ang + 90) % 180 - 90
                angs.append(abs((m[0]['angle_deg'] - a_true + 90) % 180 - 90))
    extra = len(got) - matched
    figs = [f['id'] for f in res.get('figures', [])]
    tgt = res.get('target') or {}
    check(f'{fname}: 6/6 bricks right color, no extras, figure clothes ignored, tag 2 found, red target',
          matched == 6 and extra == 0 and figs == [2] and tgt.get('color') == 'red',
          f'matched {matched}, extra {extra}, max center err {max(errs or [0]):.1f} px, '
          f'max angle err {max(angs or [0]):.1f} deg, figures {figs}, target {tgt.get("u")},{tgt.get("v")}')

# with the zone off, the red torso shows up as a brick (proves the zone is what removes it)
rc, out = cli('run', '--source', os.path.join(OUT, 'scene.png'), '--view', 'none', '--json', '--no-figure-zone')
res = json.loads([l for l in out.splitlines() if l.startswith('{')][0])
check('without the figure zone the torso is (wrongly) a brick', len(res['bricks']) > 6, f"{len(res['bricks'])} bricks")

rc, out = cli('colors', '--forget', 'green')
check('colors --forget green', rc == 0 and 'green' not in out.split('Forgot')[1].split('\n', 1)[1], out.replace('\n', ' | '))
rc, out = cli('check', '--source', os.path.join(OUT, 'scene.png'))
check('check on a picture', rc == 0 and 'PASS' in out and 'Tags seen: [2]' in out, out.replace('\n', ' | '))
rc, out = cli('run', '--source', os.path.join(OUT, 'scene.png'), '--view', 'none', '--want', 'red')
check('plain summary output', rc == 0 and 'target red: (' in out, out.strip().splitlines()[-1])


# ------------------------------------------------------------------ 3. geometry: tag range, floor points, robot pose
W, H, f = 640, 480, 600.0
K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]])
height, pitch, fwd = 15.0, 20.0, 5.0
mount = P.Mount(K, np.zeros(5), height, pitch, fwd)
Rcr = mount.R                     # camera axes in the robot frame
cam_pos = np.array([fwd, 0, height])


def project(pts_robot):
    pc = (Rcr.T @ (np.asarray(pts_robot, float) - cam_pos).T).T
    uv = (K @ pc.T).T
    return uv[:, :2] / uv[:, 2:3]


def render_world(tags=(), floor_bricks=()):
    img = np.full((H, W, 3), 235, np.float64)
    for color, corners in floor_bricks:
        cv2.fillPoly(img, [np.round(project(corners)).astype(np.int32)], color)
    for tid, center, yaw_deg in tags:  # upright 4 cm tag on a white card; face looks along yaw
        big = marker(tid, 600)
        pad = cv2.copyMakeBorder(big, 150, 150, 150, 150, cv2.BORDER_CONSTANT, value=255)  # 1 cm white margin
        a = math.radians(yaw_deg)
        n = np.array([math.cos(a), math.sin(a), 0])
        right = np.array([-math.sin(a), math.cos(a), 0])  # tag x axis as seen from the front (viewer's right)
        up = np.array([0, 0, 1.0])
        s = 3.0  # padded card half-size, cm (4 cm tag + 1 cm margin each side)
        c3 = [center - s * right + s * up, center + s * right + s * up, center + s * right - s * up,
              center - s * right - s * up]
        dst = project(c3).astype(np.float32)
        src = np.float32([[0, 0], [899, 0], [899, 899], [0, 899]])
        Hm = cv2.getPerspectiveTransform(src, dst)
        warped = cv2.warpPerspective(pad, Hm, (W, H), flags=cv2.INTER_AREA, borderValue=0)
        mask = cv2.warpPerspective(np.full_like(pad, 255), Hm, (W, H), flags=cv2.INTER_NEAREST)
        img[mask > 0] = np.dstack([warped] * 3)[mask > 0]
    return np.clip(img + rng.normal(0, 2.0, img.shape), 0, 255).astype(np.uint8)


# perception with a known camera: write calib.json for this K, figures.json with landmarks
gdata = tempfile.mkdtemp(prefix='percep_geo_')
json.dump({'camera_matrix': K.tolist(), 'dist_coeffs': [0, 0, 0, 0, 0], 'image_size': [W, H]},
          open(os.path.join(gdata, 'calib.json'), 'w'))
json.dump({'dictionary': 'DICT_4X4_50', 'tag_size_cm': 4.0, 'figures': {'1': 'Emmet'},
           'landmarks': {'10': {'x_cm': 100.0, 'y_cm': 50.0, 'facing_deg': 180.0}}},
          open(os.path.join(gdata, 'figures.json'), 'w'))
per = P.Perception(gdata, W, H, 55.3, mount=(height, pitch, fwd))
per.colors.add('red', P.colorful_pixels(np.full((40, 40, 3), (35, 30, 195), np.uint8)))

# robot truly at map (60, 42) heading 8 deg -> where is landmark 10 in the robot frame?
rx, ry, rth = 60.0, 42.0, 8.0
c, s_ = math.cos(math.radians(rth)), math.sin(math.radians(rth))
lm_world = np.array([100.0, 50.0])
d = lm_world - [rx, ry]
lm_robot = np.array([c * d[0] + s_ * d[1], -s_ * d[0] + c * d[1], 8.2])
lm_yaw = 180.0 - rth  # face direction in the robot frame
fig_robot = np.array([45.0, -12.0, 8.2])
brick_xy = np.array([32.0, 6.0])
bc = np.array([[brick_xy[0] - 1.6, brick_xy[1] - 0.8, 0], [brick_xy[0] + 1.6, brick_xy[1] - 0.8, 0],
               [brick_xy[0] + 1.6, brick_xy[1] + 0.8, 0], [brick_xy[0] - 1.6, brick_xy[1] + 0.8, 0]])
img = render_world(tags=[(10, lm_robot, lm_yaw), (1, fig_robot, 175.0)], floor_bricks=[((35, 30, 195), bc)])
cv2.imwrite(os.path.join(OUT, 'geometry.png'), img)
res = per.process(img, want='red')
lm = [m for m in res['landmarks'] if m['id'] == 10]
fg = [m for m in res['figures'] if m['id'] == 1]
br = res['bricks']
true_r = np.linalg.norm(lm_robot - cam_pos)
if lm and fg and br and res['pose']:
    e_lm = math.hypot(lm[0]['x_cm'] - lm_robot[0], lm[0]['y_cm'] - lm_robot[1])
    e_fg = math.hypot(fg[0]['x_cm'] - fig_robot[0], fg[0]['y_cm'] - fig_robot[1])
    e_br = math.hypot(br[0]['x_cm'] - brick_xy[0], br[0]['y_cm'] - brick_xy[1])
    p = res['pose']
    e_pos = math.hypot(p['x_cm'] - rx, p['y_cm'] - ry)
    e_th = abs((p['heading_deg'] - rth + 180) % 360 - 180)
    check('landmark position in robot frame within 1.5 cm', e_lm < 1.5,
          f"est ({lm[0]['x_cm']}, {lm[0]['y_cm']}) true ({lm_robot[0]:.1f}, {lm_robot[1]:.1f}); range "
          f"{lm[0]['range_cm']} vs {true_r:.1f}")
    check('minifigure position within 1.5 cm', e_fg < 1.5, f"est ({fg[0]['x_cm']}, {fg[0]['y_cm']}) err {e_fg:.2f}")
    check('floor brick position within 1 cm', e_br < 1.0, f"est ({br[0]['x_cm']}, {br[0]['y_cm']}) err {e_br:.2f}")
    check('robot pose from landmark: position within 3 cm, heading within 4 deg', e_pos < 3 and e_th < 4,
          f"est ({p['x_cm']}, {p['y_cm']}, {p['heading_deg']} deg) true ({rx}, {ry}, {rth}); err {e_pos:.2f} cm, {e_th:.2f} deg")
else:
    check('geometry scene detections', False, json.dumps({k: res[k] for k in ('landmarks', 'figures', 'bricks', 'pose')})[:400])

# several distances/yaws for the landmark pose (mirror-pose robustness)
worst_p, worst_t, misses, far_poses = 0.0, 0.0, 0, 0
for dist_ in (30, 36, 42, 48, 60, 80, 100):
    for yaw_off in (-35, -15, 0, 20, 40):
        rx2, ry2, rth2 = 100 - dist_, 50 + rng.uniform(-8, 8), yaw_off * 0.3
        c2, s2 = math.cos(math.radians(rth2)), math.sin(math.radians(rth2))
        d2 = lm_world - [rx2, ry2]
        lr = np.array([c2 * d2[0] + s2 * d2[1], -s2 * d2[0] + c2 * d2[1], 8.2])
        im2 = render_world(tags=[(10, lr, 180.0 - rth2 + yaw_off)])
        # the landmark itself is rotated by yaw_off on the map for this trial
        per.fig['landmarks']['10']['facing_deg'] = 180.0 + yaw_off
        r2 = per.process(im2)
        if dist_ >= 60:
            far_poses += r2['pose'] is not None
            continue
        if not r2['pose']:
            misses += 1
            continue
        worst_p = max(worst_p, math.hypot(r2['pose']['x_cm'] - rx2, r2['pose']['y_cm'] - ry2))
        worst_t = max(worst_t, abs((r2['pose']['heading_deg'] - rth2 + 180) % 360 - 180))
per.fig['landmarks']['10']['facing_deg'] = 180.0
check('landmark pose, 20 views 30-48 cm, tag turned -35..40 deg: within 3.5 cm and 4 deg', misses <= 1 and worst_p < 3.5 and worst_t < 4,
      f'missed {misses} (30 cm can leave the frame), worst position err {worst_p:.2f} cm, worst heading err {worst_t:.2f} deg')
check('no robot pose from landmarks 60-100 cm away', far_poses == 0, f'{far_poses} far poses')

# without a mount: range only
per2 = P.Perception(gdata, W, H, 55.3)
r3 = per2.process(img)
lm3 = [m for m in r3['landmarks'] if m['id'] == 10]
check('no mount: tag range within 1.5 cm, no x/y', lm3 and abs(lm3[0]['range_cm'] - true_r) < 1.5 and 'x_cm' not in lm3[0],
      f"range {lm3[0]['range_cm'] if lm3 else None} vs {true_r:.1f}")


# ------------------------------------------------------------------ 4. calibration from photos
cal_dir = os.path.join(OUT, 'calib_views')
os.makedirs(cal_dir, exist_ok=True)
board = raster_pdf(os.path.join(OUT, 'targets', 'checkerboard_9x6_25mm.pdf'), dpi=150)
px_mm = 150 / 25.4
Kc = np.array([[580.0, 0, 316], [0, 580.0, 244], [0, 0, 1]])
bh, bw = board.shape
n_ok = 0
for i in range(16):
    rvec = np.array([rng.uniform(-0.45, 0.45), rng.uniform(-0.45, 0.45), rng.uniform(-0.3, 0.3)])
    tvec = np.array([rng.uniform(-30, 30), rng.uniform(-25, 25), rng.uniform(380, 520)])  # mm
    sheet = np.float32([[0, 0, 0], [bw / px_mm, 0, 0], [bw / px_mm, bh / px_mm, 0], [0, bh / px_mm, 0]])
    sheet -= [bw / px_mm / 2, bh / px_mm / 2, 0]
    uv, _ = cv2.projectPoints(sheet, rvec, tvec, Kc, None)
    Hm = cv2.getPerspectiveTransform(np.float32([[0, 0], [bw, 0], [bw, bh], [0, bh]]), uv.reshape(4, 2).astype(np.float32))
    v = cv2.warpPerspective(board, Hm, (640, 480), flags=cv2.INTER_AREA, borderValue=90)
    v = np.clip(v + rng.normal(0, 2, v.shape), 0, 255).astype(np.uint8)
    cv2.imwrite(os.path.join(cal_dir, f'v{i:02d}.png'), v)
rc, out = cli('calibrate', '--from-dir', cal_dir)
cal = json.load(open(os.path.join(data, 'calib.json'))) if rc == 0 else None
if cal:
    Kf = np.array(cal['camera_matrix'])
    check('calibrate --from-dir recovers fx, fy within 1.5 %, center within 6 px',
          abs(Kf[0, 0] / 580 - 1) < 0.015 and abs(Kf[1, 1] / 580 - 1) < 0.015 and abs(Kf[0, 2] - 316) < 6 and abs(Kf[1, 2] - 244) < 6,
          out.strip().splitlines()[-1])
else:
    check('calibrate --from-dir', False, out[-300:])


# ------------------------------------------------------------------ 5. OpenCV 4.6 (Raspberry Pi OS) ArUco API
real = cv2.aruco


class OldAruco(types.SimpleNamespace):
    pass


old = OldAruco(**{k: getattr(real, k) for k in dir(real) if not k.startswith('_') and k not in
                  ('ArucoDetector', 'DetectorParameters', 'generateImageMarker')})
old.DetectorParameters_create = real.DetectorParameters
old.detectMarkers = lambda g, d, parameters=None: real.ArucoDetector(d, parameters).detectMarkers(g)
old.drawMarker = lambda d, i, side: real.generateImageMarker(d, i, side)
cv2.aruco = old
try:
    if not hasattr(real, 'ArucoDetector'):
        raise RuntimeError('skip')
    tf = P.TagFinder()
    ids = sorted(t[0] for t in tf.detect(cv2.cvtColor(cv2.imread(os.path.join(OUT, 'scene.png')), cv2.COLOR_BGR2GRAY)))
    import make_targets as MT
    cells = MT.marker_cells('DICT_4X4_50', 3)
    check('old ArUco API path (4.6): detect + drawMarker', ids == [2] and cells.shape == (6, 6), f'ids {ids}')
except RuntimeError:
    print('SKIP old ArUco API emulation (this OpenCV already uses the old API)')
finally:
    cv2.aruco = real


# ------------------------------------------------------------------ 6. browser stream
import socket
import time
import urllib.request

_s = socket.socket(); _s.bind(('127.0.0.1', 0)); PORT = _s.getsockname()[1]; _s.close()

proc = subprocess.Popen([sys.executable, os.path.join(SRC, 'perception.py'), 'run', '--source',
                         os.path.join(OUT, 'scene.png'), '--view', 'stream', '--port', str(PORT), '--data', data],
                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
jpg, page = b'', b''
for _ in range(40):
    try:
        jpg = urllib.request.urlopen(f'http://127.0.0.1:{PORT}/snapshot.jpg', timeout=1).read()
        page = urllib.request.urlopen(f'http://127.0.0.1:{PORT}/', timeout=1).read()
        if jpg:
            break
    except Exception:
        time.sleep(0.25)
proc.terminate()
proc.wait(5)
check('browser view serves page + snapshot', jpg[:2] == b'\xff\xd8' and b'/stream' in page, f'{len(jpg)} bytes')
_b = socket.socket(); _b.bind(('0.0.0.0', 0)); _b.listen(1); busy = _b.getsockname()[1]
rc, out = cli('run', '--source', os.path.join(OUT, 'scene.png'), '--view', 'stream', '--port', str(busy))
_b.close()
check('busy port gives a clear message', rc != 0 and 'Pick another' in out, out.strip().splitlines()[-1])

print(f"\n{sum(ok for _, ok in results)}/{len(results)} passed; pictures in {OUT}")
sys.exit(0 if all(ok for _, ok in results) else 1)
