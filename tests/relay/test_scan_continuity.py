import pytest

from perception import recipient_live as live


def test_server_scan_survives_background_tab_and_frame_jitter(monkeypatch):
    monkeypatch.setattr(live, "clock", lambda: 100.0)
    monkeypatch.setattr(live, "cancel", live.threading.Event())
    monkeypatch.setattr(live, "watched", 0)
    monkeypatch.setattr(live, "fresh", 99.35)
    live.guard(scanning=True)
    with pytest.raises(RuntimeError, match="dashboard"):
        live.guard()
    monkeypatch.setattr(live, "watched", 100)
    with pytest.raises(RuntimeError, match="camera"):
        live.guard()


def test_scan_reports_stream_failure_and_honors_stop(monkeypatch):
    monkeypatch.setattr(live, "clock", lambda: 100.0)
    monkeypatch.setattr(live, "fresh", 98)
    monkeypatch.setattr(live, "cancel", live.threading.Event())
    monkeypatch.setattr(live, "view", {"error": "Stale robot link"})
    with pytest.raises(RuntimeError, match="Stale robot link"):
        live.guard(scanning=True)
    live.cancel.set()
    with pytest.raises(RuntimeError, match="Stop requested"):
        live.guard(scanning=True)
