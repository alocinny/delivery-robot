"""Mission rules and durable semantic stations; no ROS or simulator dependencies."""
from dataclasses import asdict, dataclass
from enum import Enum
import json
import math
from pathlib import Path
import re
import tempfile


@dataclass(frozen=True)
class Station:
    name: str
    x: float
    y: float
    yaw: float
    frame: str = 'map'

    def __post_init__(self):
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,64}', self.name):
            raise ValueError('Station name must contain 1..64 letters, digits, _ or -')
        if self.frame != 'map':
            raise ValueError('Stations must be registered in map')
        if not all(math.isfinite(v) for v in (self.x, self.y, self.yaw)):
            raise ValueError('Station coordinates must be finite')


class StationStore:
    """Atomic JSON replacement. Caller serializes concurrent access."""
    def __init__(self, path):
        self.path = Path(path).expanduser()
        self.stations = {}
        if self.path.exists():
            data = json.loads(self.path.read_text())
            if data.get('schema_version') != 1:
                raise ValueError('Unsupported station file version')
            for item in data['stations']:
                station = Station(**item)
                if station.name in self.stations:
                    raise ValueError('Duplicate station in persisted file')
                self.stations[station.name] = station

    def register(self, station):
        updated = dict(self.stations)
        updated[station.name] = station
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temporary = None
        try:
            with tempfile.NamedTemporaryFile(mode='w', dir=self.path.parent,
                                             prefix='.stations-', delete=False) as out:
                temporary = Path(out.name)
                json.dump({'schema_version': 1,
                           'stations': [asdict(s) for s in updated.values()]}, out,
                          allow_nan=False, indent=2)
                out.flush()
                import os
                os.fsync(out.fileno())
            temporary.replace(self.path)
        finally:
            if temporary is not None:
                temporary.unlink(missing_ok=True)
        self.stations = updated

    def route(self, source, destination):
        if source == destination:
            raise ValueError('Source and destination must differ')
        try:
            return self.stations[source], self.stations[destination]
        except KeyError as exc:
            raise ValueError(f'Unknown station: {exc.args[0]}') from exc


class State(str, Enum):
    TO_PICKUP = 'to_pickup'
    WAIT_PICKUP = 'waiting_pickup'
    TO_DROPOFF = 'to_dropoff'
    WAIT_DROPOFF = 'waiting_dropoff'
    SUCCEEDED = 'succeeded'
    FAILED = 'failed'
    CANCELED = 'canceled'


class Mission:
    def __init__(self, source, destination):
        if source.name == destination.name:
            raise ValueError('Source and destination must differ')
        self.source, self.destination = source, destination
        self.state = State.TO_PICKUP

    @property
    def target(self):
        if self.state == State.TO_PICKUP:
            return self.source
        if self.state == State.TO_DROPOFF:
            return self.destination
        raise ValueError('Mission is not navigating')

    def arrived(self):
        transitions = {State.TO_PICKUP: State.WAIT_PICKUP,
                       State.TO_DROPOFF: State.WAIT_DROPOFF}
        if self.state not in transitions:
            raise ValueError('Unexpected navigation result')
        self.state = transitions[self.state]

    def confirm(self):
        transitions = {State.WAIT_PICKUP: State.TO_DROPOFF,
                       State.WAIT_DROPOFF: State.SUCCEEDED}
        if self.state not in transitions:
            raise ValueError('Mission is not waiting for load confirmation')
        self.state = transitions[self.state]

    def finish(self, state):
        if state not in (State.FAILED, State.CANCELED):
            raise ValueError('Invalid terminal transition')
        if self.state in (State.SUCCEEDED, State.FAILED, State.CANCELED):
            raise ValueError('Mission already finished')
        self.state = state
