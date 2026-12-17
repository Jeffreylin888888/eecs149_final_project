"""Robot-free camera replay and approach tests."""

from pathlib import Path

import cv2
import numpy as np
import pytest

from perception import brick_pid as bp


def photo(name):
    if not (
        Path(__file__).resolve().parents[2] / "perception/tests/data/carpet"
    ).exists():
        pytest.skip("Local recorded C270 frames are optional")
    im = cv2.imread(
        str(
            Path(__file__).resolve().parents[2]
            / "perception/tests/data/carpet"
            / f"{name}.jpg"
        )
    )
    assert im is not None
    return im


@pytest.mark.parametrize(
    "name,color", [("near", "yellow"), ("pink-test", "pink"), ("cyan-test", "cyan")]
)
def test_actual_centered_bricks_still_need_depth(name, color):
    m = bp.Vision(color).measure(photo(name))
    assert m["close"] and abs(m["side"]) < 0.1 and m["distance"] > 2
    with pytest.raises(RuntimeError):
        bp.verify([m] * 3)


@pytest.mark.parametrize(
    "name,color", [("wide", "pink"), ("diagonal", "pink"), ("yellow-wide", "yellow")]
)
def test_no_close_at_wrong_angle(name, color):
    with pytest.raises(RuntimeError):
        bp.Vision(color).measure(photo(name))


def test_yesterdays_lift():
    v = bp.Vision("pink")
    for f in [180053, 180073, 180107, 180124, 180158, 180194, 180212, 180245]:
        m = v.measure(photo(f"approach-{f}"))
        if f == 180124:
            assert m["distance"] == pytest.approx(1, abs=0.03)
    assert abs(m["distance"]) < 0.1 and abs(m["side"]) < 0.1
    assert v.measure(photo("approach-180426")) is None
    assert bp.Vision("yellow").measure(photo("empty")) is None
    for bad in (
        None,
        dict(m, side=0.11),
        dict(m, distance=-0.3),
        dict(m, angle=None),
        dict(m, alone=False),
        dict(m, width=450),
    ):
        with pytest.raises(RuntimeError):
            bp.verify([m, m, bad])


class Replay:
    seq = 0

    def __init__(self, nums):
        self.nums = iter(nums)

    def frame(self):
        self.seq += 1
        im = photo(f"approach-{next(self.nums)}")
        return cv2.imencode(".jpg", im, [cv2.IMWRITE_JPEG_QUALITY, 98])[
            1
        ].tobytes() + bytes([self.seq])


def test_approach_to_final_recheck(tmp_path):
    cam = Replay(
        [180053, 180073, 180107, 180124, 180158, 180194, 180212, 180245] + [180245] * 4
    )
    data = {"tags": {}, "bricks": {"pink": {"x": 15, "y": 0}}}

    def pose():
        return {
            "x": [0, 0, 0.15, 0.35, 0.5, 0.7, 1.2, 1.3, 1.4][min(cam.seq, 8)],
            "y": 0,
            "theta": 0,
        }

    sent = []
    confirm = bp.approach(
        "pink", data, cam, pose, sent.append, lambda m: None, tmp_path
    )
    assert "F" in sent and sent[-1] == "S" and "P" not in sent
    confirm()
    assert len(list(tmp_path.glob("pink-final-*.jpg"))) == 3
