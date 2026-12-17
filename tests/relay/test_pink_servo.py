"""Regression checks for the upward-tilted C270 and pink pickup on carpet."""

import math
import cv2
import numpy as np
import pytest
from perception import brick_insert as insert, brick_lock, brick_pid as bp


def frame(cx=365, width=248, height=170, *, bottom=720):
    im = np.full((720, 1280, 3), 130, np.uint8)
    left = int(cx - width / 2)
    im[bottom - height : bottom, left : left + width] = (123, 20, 162)
    return im


def test_front_face_requires_history_and_preserves_prior_mount():
    v = bp.Vision("pink")
    assert bp.pink_face.measure(frame()) is None
    for width, h, y in [
        (145, 190, 694),
        (168, 196, 720),
        (200, 190, 720),
        (224, 180, 720),
        (248, 161, 720),
    ]:
        m = v.measure(frame(488 - 0.615 * width, width, h, bottom=y))
        assert m["profile"] == "pink-low"
    bp.verify([m] * 3)
    assert abs(m["distance"]) < 0.05
    with pytest.raises(RuntimeError):
        v.measure(frame(cx=960))
    with pytest.raises(RuntimeError):
        bp.verify([m, m, dict(m, alone=False)])
    # A broad silhouette still gives a center, but this width is past grip depth.
    wide = bp.Vision("pink").measure(frame(width=280, height=165, bottom=620))
    assert wide["width"] == 280 and wide["distance"] < -0.25
    with pytest.raises(RuntimeError):
        bp.verify([wide] * 3)


class Camera:
    seq = 0

    def __init__(self, im):
        self.raw = cv2.imencode(".jpg", im)[1].tobytes()

    def frame(self):
        self.seq += 1
        return self.raw + str(self.seq).encode()


@pytest.mark.parametrize(
    "fault", ["none", "stall", "shift", "empty", "frozen", "turn", "overrun"]
)
def test_insertion_uses_pose_and_fresh_color(fault):
    camera = Camera(frame())
    p = dict(x=4.0, y=2.0, theta=90.0)
    pulses = []

    def drive(t):
        assert 0.038 <= t <= 0.145
        pulses.append(t)
        if fault == "stall":
            return
        p["y"] += t * 8
        if fault == "turn":
            p["theta"] += 8
        if fault == "overrun":
            p["y"] += 6
        if fault == "shift":
            camera.raw = Camera(frame(cx=850)).raw
        if fault == "empty":
            camera.raw = Camera(frame(width=0)).raw
        if fault == "frozen":
            camera.frame = lambda: camera.raw

    def run():
        return insert.insert(camera, p.copy, drive, lambda _: None)

    if fault == "none":
        check = run()
        check()
        assert p["y"] - 2 == pytest.approx(3 + 1.8, abs=0.3)
        p["y"] += 1
        with pytest.raises(RuntimeError):
            check()
    else:
        with pytest.raises(RuntimeError):
            run()
        assert len(pulses) <= 3


def test_register_from_two_anchors_without_mutating_scan():
    pose = dict(x=-10.0, y=-20.0, theta=60.0)
    scan = dict(
        origin=dict(x=0, y=0, theta=0),
        tags={"0": dict(x=-45, y=0)},
        bricks={"cyan": dict(x=38, y=46), "pink": dict(x=51, y=39)},
    )
    frame_items = [
        dict(color="pink", local=[72, -2.5]),
        dict(color="cyan", local=[63, 14]),
    ]
    corrected = brick_lock.register(scan, "pink", pose, [frame_items] * 4)
    assert 18 < corrected["localization"]["rotation"] < 25
    assert scan["origin"]["x"] == 0
    assert corrected["origin"]["x"] == -10
    for invalid in (
        [frame_items[0]],
        frame_items * 2,
        [frame_items[0], dict(color="cyan", local=[60, -10])],
    ):
        with pytest.raises(RuntimeError):
            brick_lock.register(scan, "pink", pose, [invalid] * 4)


def test_center_at_range_and_user_confirmed_grip_on_carpet():
    # Real measurements from the Dec 16 second run. Use the image center
    # at range, then steer to the measured jaw axis during insertion.
    errors = bp.pink_face.errors
    assert errors(dict(center_px=640, width_px=67), bp.nav.FOCAL)[1] == 0
    depth, lateral = errors(dict(center_px=329.5, width_px=243), bp.nav.FOCAL)
    assert depth == pytest.approx(0.17, abs=0.01)
    assert lateral == pytest.approx(-0.06, abs=0.01)
    assert abs(errors(dict(center_px=602, width_px=255), bp.nav.FOCAL)[1]) > 1
    assert insert.DEPTH_CM == pytest.approx(4.8)


def test_visible_pink_overrides_bad_map_heading(tmp_path, monkeypatch):
    from types import SimpleNamespace

    state = dict(x=0, y=0, theta=0)
    clock = [0.0]
    commands = []
    camera = SimpleNamespace(seq=0)

    def sample(self, cam):
        cam.seq += 1
        if cam.seq == 1:
            return dict(center_only=True, offset_px=-184, close=False)
        if cam.seq == 2:
            return None
        raise RuntimeError("end of replay")

    def sleep(t):
        clock[0] += t

    monkeypatch.setattr(bp.Vision, "sample", sample)
    with pytest.raises(RuntimeError, match="end of replay"):
        bp.approach(
            "pink",
            dict(tags={}, bricks={"pink": dict(x=35, y=-11)}),
            camera,
            state.copy,
            commands.append,
            lambda _: None,
            tmp_path,
            clock=lambda: clock[0],
            sleep=sleep,
        )
    assert "L" in commands and "R" not in commands and commands[-1] == "S"
