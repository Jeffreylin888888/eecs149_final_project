"""Offline regressions for live C270 mapping. No camera or command calls."""

import cv2
import numpy as np
import pytest
from perception import scan_bricks as b


@pytest.mark.parametrize("width,edge", [(40, "short"), (80, "wide"), (56, "oblique")])
def test_faces(width, edge):
    frame = np.full((720, 1280, 3), 145, np.uint8)
    assert not b.detect(frame)
    for x, color in zip(
        [350, 580, 860], [(0, 225, 255), (225, 170, 10), (160, 20, 210)]
    ):
        cv2.rectangle(frame, (x, 200), (x + width, 250), color, -1)
    objects = b.detect(frame)
    assert [q["color"] for q in objects] == list(b.COLORS)
    assert all(
        q["edge"] == edge and bool(q["line"]) == (edge == "short") for q in objects
    )
    b.draw(frame, objects)


def test_repeat_and_reject_outliers():
    hits = [(np.array([20, 30]), "short")] * 2
    assert b.estimate(hits) is None
    assert b.estimate(hits * 2 + [(np.array([-60, 40]), "wide")]) == dict(
        x=20, y=30, edge="short", observations=4
    )
    assert b.estimate(hits + [(np.array([-60, 40]), "wide")] * 2) is None


def test_order_wrap_and_swapped_colors():
    origin = {"x": 0, "y": 0}
    points = {
        k: dict(zip(("x", "y"), b.n.rotation(-165 - i * 30) @ [60, 0]))
        for i, k in enumerate(b.ORDER)
    }
    tags = {k: points[k] for k in b.ORDER[:4]}
    bricks = {k: points[k] for k in b.COLORS}
    assert b.validate(tags, bricks, origin)
    bricks["cyan"], bricks["pink"] = bricks["pink"], bricks["cyan"]
    assert not b.validate(tags, bricks, origin)


def test_sweep_ignores_out_of_order_until_confirmed():
    pose = dict(x=0, y=0, theta=0)
    sweep = b.SweepMap(pose)

    def hit(angle, color=None):
        return dict(local=b.n.rotation(-angle) @ [65, 0], color=color, edge="short")

    wrong = hit(22, "yellow")
    yellow, cyan, pink = [hit(a, c) for a, c in zip((140, 175, 200), b.COLORS)]
    for _ in range(30):
        sweep.observe(pose, {0: hit(0), 2: hit(80)}, [wrong])
    assert set(sweep.tags) == {"0"}
    assert not sweep.hits["yellow"]
    for _ in range(6):
        sweep.observe(pose, {1: hit(40), 2: hit(80), 3: hit(110)}, [wrong, cyan, pink])
    assert len(sweep.tags) == 4 and not sweep.bricks
    assert not sweep.hits["yellow"]
    for _ in range(3):
        sweep.observe(pose, {}, [wrong, yellow])
    assert list(sweep.bricks) == ["yellow"]
    assert b.confirmed_items(pose, [wrong, yellow], sweep.bricks) == [yellow]
    for _ in range(5):
        sweep.observe(pose, {}, [pink, cyan])
    assert list(sweep.bricks) == list(b.COLORS)
    assert b.validate(sweep.tags, sweep.bricks, sweep.origin)
    sweep.rotate_history(dict(x=2, y=-1), 8.0)
    assert b.validate(sweep.tags, sweep.bricks, sweep.origin)
    assert sweep.origin["theta"] == 8
    assert np.allclose(
        b.n.point(sweep.tags["0"]), [2, -1] + b.n.rotation(8) @ [63, 1], atol=0.01
    )


def test_pale_pink_side_needs_a_saturated_core_and_stays_out_of_close_mask():
    hsv = np.zeros((720, 1280, 3), np.uint8)
    hsv[:, :, 2] = 180
    hsv[360:418, 810:882] = (159, 100, 220)
    assert b.detect(cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)) == []
    hsv[360:418, 810:845] = (159, 180, 220)
    frame = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    (pink,) = b.detect(frame)
    assert pink["color"] == "pink" and pink["box"][2] == 72
    assert b.find_blocks(frame)[0]["bbox_px"][2] == 35
    hsv[360:418, 810:882] = (0, 0, 180)
    hsv[160:490, 500:750] = (159, 100, 220)
    hsv[160:490, 500:665] = (159, 180, 220)
    close = cv2.cvtColor(hsv, cv2.COLOR_HSV2BGR)
    assert b.find_blocks(close, distant_pink=True)[0] == b.find_blocks(close)[0]


def test_only_pink_then_id0_closes_lap():
    pose = dict(x=0, y=0, theta=0)
    tag = {0: dict(local=[40, 0])}
    lap = b.StartTagReturn()
    sweep = b.SweepMap(pose)
    for seq in range(10):
        sweep.observe(pose, tag, [])
        assert not lap.observe(seq, pose, tag, sweep)
    for seq in range(10, 17):
        assert not lap.observe(seq, pose, {}, sweep)
    assert not lap.observe(17, pose, tag, sweep)
    assert not lap.armed
    sweep.tags["1"] = dict(x=20, y=-30)
    for seq in range(18, 24):
        assert not lap.observe(seq, pose, {}, sweep)
    assert not lap.observe(24, pose, tag, sweep)
    assert not lap.observe(25, pose, tag, sweep)
    assert not lap.armed
    sweep.bricks["pink"] = dict(x=-60, y=2)
    assert not lap.observe(26, pose, {}, sweep)
    assert lap.armed
    # A single hit, a repeated frame and an inconsistent second hit cannot finish.
    assert not lap.observe(34, pose, tag, sweep)
    assert not lap.observe(34, pose, tag, sweep)
    assert not lap.observe(35, pose, {0:dict(local=[80, 0])}, sweep)
    assert not lap.observe(36, pose, {}, sweep)
    end = dict(pose, theta=47)
    assert not lap.observe(37, end, tag, sweep)
    assert lap.observe(38, end, tag, sweep)
    assert not lap.observe(39, end, tag, sweep)
    closure = lap.align(sweep, end)
    assert closure["correction_deg"] == pytest.approx(47)
    assert b.validate(sweep.tags, {}, sweep.origin)
    assert np.allclose(b.n.point(sweep.tags["0"]), b.n.project(end, [40, 0]))
