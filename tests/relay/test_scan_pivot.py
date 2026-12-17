"""Replay a scan that lost wheel odometry after seeing pink."""

import json
import math

import pytest

from perception import recipient_live as live, brick_lock


def scan(tmp_path, end_range):
    rows, items = [], []
    start = dict(x=0, y=0, theta=0)
    stop = dict(x=26, y=10, theta=-140)
    for idx, angle in enumerate((0, 40, 75, 110, 135, 150, 165)):
        p = dict(start, theta=-angle)
        for _ in range(5):
            seq = len(rows)
            ids = {}
            if idx < 4:
                ids[str(idx)] = dict(local=[44 if idx == 0 else 60, 0])
            else:
                hit = dict(color=live.bricks.ORDER[idx], local=[51, 0], edge="short")
                items.append([seq, p, [hit]])
            rows.append([seq, p, ids, angle])
    rows.append([len(rows), stop, {}, 325])
    for _ in range(5):
        rows.append([len(rows), stop, {"0": dict(local=[end_range, 0])}, 352])
    for name, entries in (("frames", rows), ("bricks", items)):
        (tmp_path / f"{name}.jsonl").write_text("\n".join(map(json.dumps, entries)))
    sweep, lap = live.restore_sweep(tmp_path, rows[:-5])
    for num, pose, ids, _ in rows[-5:]:
        lap.observe(num, pose, ids, sweep)
    return sweep, lap, stop


def test_wheel_drift_reanchors_before_pick(tmp_path):
    sweep, lap, stop = scan(tmp_path, 39)
    assert math.dist(live.n.point(sweep.origin), live.n.point(stop)) > 25
    fixed, closure = live.close_sweep(tmp_path, sweep, lap, stop, 212, None)
    assert live.bricks.validate(fixed.tags, fixed.bricks, fixed.origin)
    assert live.n.point(fixed.origin) == pytest.approx(live.n.point(stop))
    assert closure["method"] == "camera_pivot"
    pink = live.n.point(fixed.bricks["pink"]) - live.n.point(stop)
    assert math.hypot(*pink) == pytest.approx(51, abs=0.01)
    assert live.n.wrap(stop["theta"] - live.n.bearing(pink)) == pytest.approx(
        165, abs=0.02
    )
    data = dict(
        origin=fixed.origin,
        tags=fixed.tags,
        bricks=fixed.bricks,
        id0_return=closure,
        size_cm=4,
        dictionary=live.n.DICTIONARY,
        complete=True,
        order_ok=True,
        all_seven=True,
    )
    # A fresh, stationary view after the camera turn precedes camera tracking.
    pose = dict(stop, theta=live.n.bearing(pink))
    hits = [[dict(color="pink", local=[51, 0])] for _ in range(5)]
    registered = brick_lock.register(data, "pink", pose, hits)
    assert registered["localization"]["anchors"] == ["pink"]


def test_moved_tag_does_not_authorize_reanchoring(tmp_path):
    with pytest.raises(RuntimeError, match="range changed"):
        live.close_sweep(tmp_path, *scan(tmp_path, 25), 212, None)


def test_fixed_field_keeps_original_coordinates(tmp_path):
    sweep, lap, stop = scan(tmp_path, 39)
    retained, closure = live.close_sweep(tmp_path, sweep, lap, stop, 212, {"x_min": 5})
    assert retained is sweep and "method" not in closure
