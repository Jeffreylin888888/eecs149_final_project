"""Exercise the real image processing and PID loop using only virtual devices."""

import json
import socket

import pytest

from perception.relay_sim import LAYOUTS, Lab


@pytest.mark.parametrize(
    "layout,color,noise", list(zip(LAYOUTS, ("yellow", "cyan", "pink"), (0, 5, 3)))
)
def test_scan_pick_stop(layout, color, noise, monkeypatch):
    def no_network(*args, **kwargs):
        pytest.fail("Simulation tried to open a network connection")

    monkeypatch.setattr(socket, "create_connection", no_network)
    lab = Lab(layout, noise, speed=0)
    assert not lab.submit(color)
    lab.run("scan")
    assert lab.view["progress"] == 360
    assert lab.view["ready"] and lab.motion == "S"
    assert list(lab.view["tags"]) == list("0123")
    assert list(lab.view["bricks"]) == ["yellow", "cyan", "pink"]
    assert 0 in lab.view["ids"]
    lab.run(color)
    assert lab.holding == color and lab.motion == "S"
    assert not lab.view["busy"] and not lab.submit(color)
    assert abs(lab.view["side_cm"]) <= 0.45
    assert lab.view["depth_cm"] == pytest.approx(13.15, abs=0.65)
    json.dumps(lab.view)
    assert lab.submit("clear")
    assert lab.holding is None and not lab.view["tags"] and lab.t == 0


def test_stop_and_reset():
    lab = Lab(speed=0)
    assert lab.submit("scan")
    assert not lab.submit("clear")
    assert not lab.submit("scan")
    assert lab.submit("stop")
    with lab.lock:
        assert lab.motion == "S"
        assert lab.view["status"] == "Stopped"
        assert not lab.view["ready"]
    assert lab.submit("setup/23:36/3")
    assert lab.layout == "23:36" and lab.noise == 3
    assert not lab.submit("setup/unknown/3")
    assert not lab.submit("setup/bad")
    assert lab.submit("clear")


def test_off_center_grip_can_miss(monkeypatch):
    from perception import relay_sim as sim

    lab = Lab(speed=0)
    lab.data = {"all_seven": True}
    lab.world["cyan"] = sim.np.array([13.15, 3.0])
    monkeypatch.setattr(sim.brick_lock, "acquire", lambda *args: {})
    monkeypatch.setattr(sim.pid, "approach", lambda *args: lambda: None)
    with pytest.raises(RuntimeError, match="outside jaws"):
        lab.run("cyan")
    assert lab.holding is None and lab.motion == "S"
    assert lab.view["side_cm"] == 3.0
