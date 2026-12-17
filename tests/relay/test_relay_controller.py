"""Synthetic vision and controller regressions for Relay."""

import cv2
import numpy as np
import pytest

from perception import brick_pid as bp


@pytest.mark.parametrize(
    "color,bgr",
    [("cyan", (230, 205, 25)), ("pink", (123, 20, 162)), ("yellow", (15, 210, 255))],
)
def test_center_ignores_apparent_yaw(color, bgr):
    im = np.full((720, 1280, 3), 130, np.uint8)
    # A broad silhouette previously triggered a side detour.
    im[320:430, 550:730] = bgr
    v = bp.Vision(color)
    m = v.measure(im)
    assert m["close"] and v.face["center_px"] == pytest.approx(640)
    assert m["distance"] > 0


@pytest.mark.parametrize("color,yaw", [("yellow", 0), ("cyan", 90), ("pink", -35)])
def test_pid_goes_directly_to_center_regardless_of_yaw(
    tmp_path, monkeypatch, color, yaw
):
    from types import SimpleNamespace

    state = {"x": 0.0, "y": 0.0, "theta": -60.0}
    goal = np.array([55.0, 0.0])
    now = 0.0
    cmd = "S"
    phases = []
    camera = SimpleNamespace(seq=0, frame=lambda: None)

    def send(c):
        nonlocal cmd
        cmd = c

    def sleep(dt):
        nonlocal now
        now += dt
        state["theta"] += dt * 35 * ({"L": 1, "R": -1}.get(cmd, 0))
        if cmd == "F":
            dx, dy = bp.nav.rotation(state["theta"])[:, 0] * dt * 8
            state["x"] += dx
            state["y"] += dy

    def sample(self, cam):
        cam.seq += 1
        self.previous = b"offline"
        xy = bp.local(state, goal)
        if abs(bp.nav.bearing(xy)) > 21:
            return None
        angle = (yaw - state["theta"] + 90) % 180 - 90
        return {
            "distance": xy[0] - bp.GRIP,
            "side": -xy[1],
            "yaw": angle,
            "width": 490,
            "angle": 2.5,
            "close": bool(xy[0] < 21),
            "alone": True,
        }

    monkeypatch.setattr(bp.Vision, "sample", sample)
    data = {"tags": {}, "bricks": {color: {"x": 54, "y": 1}}}
    check = bp.approach(
        color,
        data,
        camera,
        state.copy,
        send,
        phases.append,
        tmp_path,
        lambda: now,
        sleep,
    )
    check()
    assert cmd == "S"
    assert abs(state["theta"]) < 10
    assert abs(bp.local(state, goal)[1]) <= 0.1
    assert "Moving around to the short end" not in phases


@pytest.mark.parametrize(
    "color,bgr",
    [("cyan", (230, 205, 25)), ("yellow", (15, 210, 255)), ("pink", (123, 20, 162))],
)
def test_shared_jaw_lock_and_insertion(color, bgr):
    tracker = bp.Vision(color)
    for w, h, bottom in [
        (145, 190, 694),
        (168, 196, 720),
        (200, 190, 720),
        (224, 180, 720),
        (248, 161, 720),
    ]:
        im = np.full((720, 1280, 3), 130, np.uint8)
        x = int(488 - 0.615 * w - w / 2)
        im[bottom - h : bottom, x : x + w] = bgr
        m = tracker.measure(im)
        assert m["profile"] == color + "-low"
    bp.verify([m] * 3)
    raw = cv2.imencode(".jpg", im)[1].tobytes()
    assert abs(bp.brick_insert.patch(raw, 395, color) - 336) < 3
    with pytest.raises(RuntimeError):
        bp.brick_insert.patch(raw, 395, "cyan" if color != "cyan" else "pink")


def test_cyan_corridor_allows_jaw_reach_but_protects_chassis():
    {"x": 0, "y": 0, "theta": 0}
    goal = np.array([37.675, -1.91])
    nearby = np.array([37.6, 13.25])
    dest = goal - bp.nav.rotation(-21)[:, 0] * 32
    assert not bp.clear(dest, goal, [nearby])
    assert bp.approach_clear(dest, goal, [nearby])
    assert not bp.approach_clear(dest, goal, [goal + [0, 3]])
    assert not bp.approach_clear(dest, goal, [(dest + goal) / 2])


@pytest.mark.parametrize(
    "color,bgr",
    [("cyan", (230, 205, 25)), ("yellow", (15, 210, 255)), ("pink", (123, 20, 162))],
)
def test_second_patch_does_not_cancel_tracking(color, bgr):
    im = np.full((720, 1280, 3), 130, np.uint8)
    im[320:450, 590:685] = bgr
    v = bp.Vision(color)
    first = v.measure(im)
    assert first["close"]
    im[330:450, 920:1020] = bgr
    assert len(bp.blocks.find_blocks(im, distant_pink=True)) == 2
    second = v.measure(im)
    assert second["side"] == pytest.approx(first["side"])
    assert second["width"] == first["width"]
    assert v.tracked_box[0] == 590
    im[320:450, 590:685] = 130
    with pytest.raises(bp.LostFace):
        v.measure(im)


def test_cyan_falls_between_yellow_and_pink():
    def detection(color, x):
        return {"color": color, "box": [x, 312, 72, 80]}

    hits = [
        detection("cyan", 608),
        detection("yellow", 660),
        detection("cyan", 705),
        detection("pink", 870),
    ]
    assert bp.scan_bricks.select_target(hits, "cyan") is hits[2]
    assert bp.scan_bricks.select_target(hits, "pink") is hits[-1]
    assert bp.scan_bricks.select_target(hits[:-1], "pink") is None


@pytest.mark.parametrize(
    "color,bgr",
    [("cyan", (230, 205, 25)), ("yellow", (15, 210, 255)), ("pink", (123, 20, 162))],
)
def test_growing_face_crosses_row_300(color, bgr):
    # The cyan stop had a short edge near x=623, top y=287, foot y=504.
    tracker = bp.Vision(color)
    for width, top, foot in [(125, 306, 475), (148, 287, 504), (180, 263, 523)]:
        im = np.full((720, 1280, 3), 130, np.uint8)
        x = 623 - width // 2
        im[top:foot, x : x + width] = bgr
        m = tracker.measure(im)
        assert m["close"] and m["width"] == pytest.approx(width)
        assert tracker.low_face["center_px"] == pytest.approx(623, abs=1)
        assert bp.Vision(color).measure(im)["close"]
    # A similar patch above the floor must not replace the target.
    im[:] = 130
    im[30:290, 533:713] = bgr
    with pytest.raises(bp.LostFace):
        tracker.measure(im)


def test_resume_after_cyan_face_loss(monkeypatch, tmp_path):
    import json
    from types import SimpleNamespace

    from perception import recipient_live as live

    monkeypatch.setattr(live.n, "ROOT", tmp_path)
    monkeypatch.setattr(live, "view", {})
    pose = {"x": 2.58, "y": 0.0, "theta": 0.0}
    live.n.save(tmp_path / "current.json", {"folder": str(tmp_path)})
    live.n.save(
        tmp_path / "map.json",
        {
            "all_seven": True,
            "tags": {},
            "bricks": {"cyan": {"x": 26.0, "y": 0.0}},
            "origin": {"x": -30.0, "y": 0.0, "theta": 0.0},
        },
    )
    rows = [
        {
            "color": "cyan",
            "pose": dict(pose, x=0.0),
            "measurement": {"close": True, "distance": 8.27},
        }
    ]
    rows.extend({"color": "cyan", "pose": pose, "measurement": None} for _ in range(8))
    rows.append({"color": "cyan", "phase": "Approaching cyan"})
    (tmp_path / "pickup.jsonl").write_text("\n".join(map(json.dumps, rows)))
    im = np.full((720, 1280, 3), 130, np.uint8)
    im[287:504, 549:697] = (230, 205, 25)
    raw = cv2.imencode(".jpg", im)[1].tobytes()
    seq = iter(range(12))
    camera = SimpleNamespace(
        state=lambda: {"pose": pose.copy()}, frame=lambda: raw + bytes([next(seq)])
    )
    with pytest.raises(RuntimeError, match="recent target"):
        live.recover_approach(camera, "yellow")
    saved = live.recover_approach(camera, "cyan")
    assert live.view["can_pick"] and live.view["retry_color"] == "cyan"
    assert json.loads((saved / "map.json").read_text())["last_pose"] == pose


@pytest.mark.parametrize("left,turn", [(True, "L"), (False, "R")])
def test_clipped_cyan_turns_only(tmp_path, left, turn):
    im = np.full((720, 1280, 3), 130, np.uint8)
    x = 0 if left else 1020
    im[244:565, x : x + 260] = (230, 205, 25)
    m = bp.Vision("cyan").measure(im)
    assert m["center_only"] and m["near"] and "distance" not in m
    raw = cv2.imencode(".jpg", im)[1].tobytes()

    class Camera:
        seq = 0

        def frame(self):
            self.seq += 1
            if self.seq > 1:
                raise RuntimeError("replay done")
            return raw

    sent = []
    with pytest.raises(RuntimeError, match="replay done"):
        bp.approach(
            "cyan",
            {"tags": {}, "bricks": {"cyan": {"x": 17.0, "y": 0.0}}},
            Camera(),
            lambda: {"x": 0.0, "y": 0.0, "theta": 0.0},
            sent.append,
            lambda _: None,
            tmp_path,
        )
    assert sent[0] == turn and sent[-1] == "S" and "F" not in sent


def test_insertion_follows_visible_color_before_bottom_crop():
    im = np.full((720, 1280, 3), 130, np.uint8)
    im[258:598, 212:460] = (230, 205, 25)
    raw = cv2.imencode(".jpg", im)[1].tobytes()
    assert bp.brick_insert.patch(raw, 335, "cyan") == pytest.approx(336, abs=3)


def test_cruise_stays_continuous_as_cyan_crosses_row_300():
    tracker = bp.Vision("cyan")
    ranges = []
    for h in [65, 73, 84, 85, 86, 90]:
        im = np.full((720, 1280, 3), 130, np.uint8)
        top = 335 - h // 2
        im[top : top + h, 598:694] = (230, 205, 25)
        m = tracker.measure(im)
        ranges.append(m["distance"] + m["grip"])
    assert ranges[1] == pytest.approx(46, abs=2)
    assert np.max(np.abs(np.diff(ranges))) < 6
    assert np.max(np.diff(ranges)) <= 0


def test_visible_target_survives_bad_scan_and_range_jump(tmp_path, monkeypatch):
    from types import SimpleNamespace

    cam = SimpleNamespace(seq=0)
    sent = []

    def sample(self, camera):
        camera.seq += 1
        if camera.seq > 5:
            raise RuntimeError("replay done")
        if camera.seq < 4:
            return {
                "distance": 36.8,
                "side": 0.34,
                "width": 92,
                "close": False,
                "cruising": True,
            }
        return {
            "distance": 15.6,
            "side": 0.42,
            "width": 87.0,
            "close": True,
            "profile": "cyan-low",
            "grip": 17.96,
            "alone": True,
        }

    monkeypatch.setattr(bp.Vision, "sample", sample)
    with pytest.raises(RuntimeError, match="replay done"):
        bp.approach(
            "cyan",
            {"tags": {}, "bricks": {"cyan": {"x": 85.0, "y": 0.0}}},
            cam,
            lambda: {"x": 0.0, "y": 0.0, "theta": 0.0},
            sent.append,
            lambda _: None,
            tmp_path,
        )
    assert sent.count("F") >= 3 and sent[-1] == "S"


def test_cruise_filters_one_noisy_frame_then_steers():
    v = bp.Vision("cyan")
    measurements = []
    for offset in (4, 7, 95, 5, -103, -90):
        im = np.full((720, 1280, 3), 130, np.uint8)
        im[298:371, 591 + offset : 689 + offset] = (230, 205, 25)
        measurements.append(v.measure(im))
    assert all(m["cruising"] and abs(m["side"]) < 0.3 for m in measurements[:5])
    assert measurements[5]["center_only"] and measurements[5]["offset_px"] < -64


def test_turn_does_not_permanently_lose_cyan():
    tracker = bp.Vision("cyan")
    im = np.full((720, 1280, 3), 130, np.uint8)
    im[316:454, 551:723] = (230, 205, 25)
    assert tracker.measure(im)["close"]
    im[:] = 130
    im[318:470, 178:381] = (230, 205, 25)
    with pytest.raises(bp.LostFace):
        tracker.measure(im)
    m = tracker.measure(im)
    assert m["center_only"] and m["near"] and m["offset_px"] < -350
    assert "distance" not in m
    im[:] = 130
    im[318:470, 539:742] = (230, 205, 25)
    assert tracker.measure(im)["close"]
