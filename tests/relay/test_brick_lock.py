"""A late brick can be acquired past a wrong map bearing without driving."""
from types import SimpleNamespace

import numpy as np
import pytest

from perception import brick_lock as lock


@pytest.mark.parametrize("color,expected", [("cyan", 142), ("yellow", 15), ("pink", 212)])
def test_pivot_keeps_scan_direction_until_live_lock(monkeypatch, color, expected):
    # A stationary confirmation fails once before the real target is seen.
    seen = [{"color": color, "local": [50, 0]}]
    frames = iter([[]] * 8 + [seen] + [[]] * 5 + [[]] * 36 + [seen] * 6)
    raw = iter(bytes([i]) for i in range(100))
    im = np.zeros((720, 1280, 3), np.uint8)
    im[:350] = 200
    monkeypatch.setattr(lock.cv2, "imdecode", lambda *_: im)
    monkeypatch.setattr(lock.scan_bricks, "detect", lambda _: next(frames))
    monkeypatch.setattr(lock.scan_yaw, "background_turn", lambda *_: 5.0)
    start = dict(x=0., y=0., theta=0.)
    x, y = lock.nav.rotation(-expected) @ [50., 0.]
    data = dict(origin=start.copy(), tags={}, bricks={color: dict(x=x, y=y)})
    commands = []

    def send(cmd):
        commands.append(cmd)
        if cmd == "R":
            start["theta"] -= 5

    result = lock.acquire(data, color, SimpleNamespace(frame=lambda: next(raw)),
                          start.copy, send, lambda: None, lambda _: None)
    assert commands.count("R") == 45
    assert set(commands) == {"R", "S"} and commands[-1] == "S"
    assert result["localization"]["anchors"] == [color]
    assert result["last_pose"]["theta"] == -225


@pytest.mark.parametrize("color", ["cyan", "pink", "yellow"])
def test_visible_off_axis_goes_straight_to_pid(monkeypatch, color):
    pose = dict(x=0., y=0., theta=0.)
    data = dict(origin=pose.copy(), tags={}, bricks={color: dict(x=0., y=50.)})
    im = np.zeros((720, 1280, 3), np.uint8)
    im[:350] = 200
    monkeypatch.setattr(lock.cv2, "imdecode", lambda *_: im)
    monkeypatch.setattr(lock.scan_bricks, "detect",
                        lambda _: [dict(color=color, local=[48., 10.])])
    commands = []
    result = lock.acquire(data, color, SimpleNamespace(frame=lambda: b"first"),
                          pose.copy, commands.append, lambda: pytest.fail("pivot"),
                          lambda _: None)
    assert commands == ["S"]
    assert result["bricks"][color] == dict(x=48., y=10.)
    assert data["bricks"][color] == dict(x=0., y=50.)


def test_encoder_tick_after_settle_uses_latest_pose(monkeypatch):
    pose = dict(x=0., y=0., theta=0.)
    data = dict(origin=pose.copy(), tags={}, bricks={"cyan": dict(x=50., y=0.)})
    im = np.zeros((720, 1280, 3), np.uint8)
    im[:350] = 200
    monkeypatch.setattr(lock.cv2, "imdecode", lambda *_: im)
    monkeypatch.setattr(lock.scan_yaw, "background_turn", lambda *_: None)
    seq = 0

    def frame():
        nonlocal seq
        seq += 1
        if seq == 4:
            pose.update(x=0.1, theta=-0.2)
        return bytes([seq])

    monkeypatch.setattr(lock.scan_bricks, "detect", lambda _: (
        [] if seq == 1 else [dict(color="cyan", local=[49., -3.4])]))
    commands = []
    result = lock.acquire(data, "cyan", SimpleNamespace(frame=frame),
                          pose.copy, commands.append, lambda: None, lambda _: None)
    assert commands.count("R") == 1 and commands[-1] == "S"
    assert result["last_pose"] == pose and pose["x"] == 0.1
    assert lock.nav.point(result["bricks"]["cyan"]) == pytest.approx(
        lock.nav.project(pose, [49., -3.4]))
