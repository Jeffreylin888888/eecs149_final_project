from perception import recipient_live as live


def test_clear_only_idle(monkeypatch, tmp_path):
    monkeypatch.setattr(live.n, 'ROOT', tmp_path)
    old = tmp_path / 'current.json'
    old.write_text('{}')
    archive = tmp_path / 'map.json'
    archive.write_text('saved')
    pose = dict(x=4, y=5, theta=30)
    monkeypatch.setattr(live,'cancel',live.threading.Event())
    monkeypatch.setattr(live,'view',dict(pose=pose, tags={'0':{}}, bricks={'pink':{}},
                                       progress=359, ready=True, can_pick=True, target='pink'))
    monkeypatch.setattr(live,'restart',[tmp_path])
    monkeypatch.setattr(live,'folder',tmp_path)
    with live.lock:
        assert not live.clear_map()
        assert old.exists() and live.view['ready']
    assert live.clear_map() and live.clear_map()
    assert not old.exists() and archive.read_text()=='saved'
    assert live.view['pose']==pose and live.folder is None and not live.restart
    assert not any(live.view[k] for k in ('progress','tags','bricks','origin','ready','can_pick','target'))
