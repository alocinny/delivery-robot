import json
from pathlib import Path
import pytest
from robot_fabric_missions.core import Mission, State, Station, StationStore


def test_complete_delivery():
    mission = Mission(Station('A', 0, 0, 0), Station('B', 1, 2, 0))
    assert mission.target.name == 'A'
    with pytest.raises(ValueError):
        mission.confirm()
    mission.arrived()
    assert mission.state == State.WAIT_PICKUP
    with pytest.raises(ValueError):
        _ = mission.target
    mission.confirm()
    assert mission.target.name == 'B'
    mission.arrived()
    mission.confirm()
    assert mission.state == State.SUCCEEDED
    with pytest.raises(ValueError):
        mission.finish(State.CANCELED)


@pytest.mark.parametrize('terminal', [State.FAILED, State.CANCELED])
def test_terminal_states(terminal):
    mission = Mission(Station('A', 0, 0, 0), Station('B', 1, 0, 0))
    mission.finish(terminal)
    assert mission.state == terminal
    with pytest.raises(ValueError):
        mission.arrived()
    with pytest.raises(ValueError):
        mission.confirm()


@pytest.mark.parametrize('name,x,frame', [('bad name', 0, 'map'), ('A', float('nan'), 'map'),
                                         ('A', float('inf'), 'map'), ('A', 0, 'odom')])
def test_invalid_station(name, x, frame):
    with pytest.raises(ValueError):
        Station(name, x, 0, 0, frame)


def test_persistence_and_route_snapshot(tmp_path):
    path = tmp_path / 'stations.json'
    store = StationStore(path)
    store.register(Station('A', 0, 0, 0))
    store.register(Station('B', 1, 2, 0))
    old_a, b = store.route('A', 'B')
    store.register(Station('A', 5, 0, 0))
    assert old_a.x == 0  # An accepted mission keeps its original poses.
    restored = StationStore(path)
    assert restored.route('A', 'B')[0].x == 5
    assert not list(tmp_path.glob('.stations-*'))
    with pytest.raises(ValueError):
        store.route('A', 'A')
    with pytest.raises(ValueError):
        store.route('A', 'missing')


def test_write_failure_preserves_memory_and_file(tmp_path, monkeypatch):
    store = StationStore(tmp_path / 'stations.json')
    store.register(Station('A', 0, 0, 0))
    original = store.path.read_bytes()
    def fail(*args):
        raise OSError('disk full')
    monkeypatch.setattr(Path, 'replace', fail)
    with pytest.raises(OSError):
        store.register(Station('B', 1, 0, 0))
    assert store.path.read_bytes() == original
    assert 'B' not in store.stations
    assert not list(tmp_path.glob('.stations-*'))


def test_corrupt_store_is_not_silently_overwritten(tmp_path):
    path = tmp_path / 'stations.json'
    path.write_text('{bad json')
    with pytest.raises(ValueError):
        StationStore(path)
    assert path.read_text() == '{bad json'


def test_version_and_duplicate_detection(tmp_path):
    path = tmp_path / 'stations.json'
    path.write_text(json.dumps({'schema_version': 2, 'stations': []}))
    with pytest.raises(ValueError):
        StationStore(path)
    s = dict(name='A', x=0, y=0, yaw=0, frame='map')
    path.write_text(json.dumps({'schema_version': 1, 'stations': [s, s]}))
    with pytest.raises(ValueError):
        StationStore(path)
