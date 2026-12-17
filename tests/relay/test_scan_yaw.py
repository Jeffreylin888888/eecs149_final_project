import cv2
import numpy as np
import pytest

from perception.scan_yaw import ScanYaw


def frames(shift):
    image = np.random.default_rng(114).integers(0, 256, (360, 640), np.uint8)
    for i in range(7):
        yield cv2.imencode(".jpg", np.roll(image, i * shift, axis=1))[1].tobytes()


@pytest.mark.parametrize("shift,wheel", [(0, 0), (6, -0.2), (-6, 0.5)])
def test_static_wrong_direction_and_healthy_wheels(shift, wheel):
    yaw = ScanYaw(700)
    for i, raw in enumerate(frames(shift)):
        assert yaw.update(i, i / 15, raw, {}, i * wheel) == 0


def test_visual_turn_rejects_stale_and_conflicting_input():
    yaw = ScanYaw(700)
    for i, raw in enumerate(frames(-6)):
        yaw.update(i, i / 15, raw, {}, -i * 0.2)
    assert 2 < yaw.offset < 5
    assert yaw.update(6, 7 / 15, raw, {}, -12) == yaw.offset
    for dt in (1 / 15, 0.32):
        yaw = ScanYaw(700)
        for i, raw in enumerate(frames(-6)):
            assert yaw.update(i, i * dt, raw, {0: {"local": [50, -i * 2]}}, 0) == 0
