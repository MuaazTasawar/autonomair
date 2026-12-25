"""Shared fakes: a small simulated copter and a clock that never really sleeps."""

import time
from types import SimpleNamespace

import pytest

from autonomair import geo
from autonomair.config import MissionConfig, Waypoint

HOME = (-35.363261, 149.165230)
MODE_NAMES = {3: "AUTO", 4: "GUIDED", 6: "RTL", 9: "LAND"}


class FakeClock:
    """Replaces time.sleep/monotonic. Sleeping advances every registered vehicle."""

    def __init__(self):
        self.now = 1000.0
        self.vehicles = []

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        for vehicle in self.vehicles:
            vehicle.tick(seconds)


class FakeParameters(dict):
    def set(self, name, value, retries=3, wait_ready=False):
        self[name] = value
        return True


class FakeCommands:
    """Mimics DroneKit: slot 0 is home and is hidden from ``count``."""

    def __init__(self, vehicle):
        self.vehicle = vehicle
        self.items = []
        self.uploaded = []
        self._next = 0

    def download(self):
        self.vehicle.home_location = self.vehicle.home_on_download
        self.vehicle._wploader.items = max(self.vehicle._wploader.items, 1)

    def wait_ready(self, **kwargs):
        return True

    def clear(self):
        self.items = []

    def add(self, command):
        self.items.append(command)

    def upload(self, timeout=None):
        self.uploaded = list(self.items)

    @property
    def count(self):
        return len(self.uploaded)

    @property
    def next(self):
        return self._next

    @next.setter
    def next(self, index):
        self._next = index


class FakeVehicle:
    def __init__(self):
        lat, lon = HOME
        self.alt = 0.0
        self.lat, self.lon = lat, lon
        self.heading = 0
        self.mode = SimpleNamespace(name="STABILIZE")
        self._armed = False
        self.is_armable = True
        self.home_on_download = SimpleNamespace(lat=lat, lon=lon, alt=584.0)
        self.home_location = None
        self.last_heartbeat = 0.2
        self.battery = SimpleNamespace(level=100, voltage=12.5)
        self.gps_0 = SimpleNamespace(fix_type=3, satellites_visible=10)
        self.attitude = SimpleNamespace(roll=0.0, pitch=0.0, yaw=0.0)
        self.velocity = [0.0, 0.0, 0.0]
        self.groundspeed = 0.0
        self.airspeed = 0.0
        self.ekf_ok = True
        self.parameters = FakeParameters()
        self._wploader = SimpleNamespace(items=0, count=lambda: self._wploader.items)
        self.commands = FakeCommands(self)
        self.modes_sent = []
        self.velocities_sent = []
        self.gotos = []
        self.closed = False
        self.accept_modes = True
        self.can_climb = True
        self.target_alt = None
        self._master = SimpleNamespace(
            target_system=1,
            target_component=1,
            mav=SimpleNamespace(
                set_mode_send=self._set_mode,
                set_position_target_local_ned_send=self._set_velocity,
            ),
        )

    # What the autopilot accepts
    def _set_mode(self, system, flag, number):
        name = MODE_NAMES[number]
        self.modes_sent.append(name)
        if self.accept_modes:
            self.mode = SimpleNamespace(name=name)
            self.target_alt = None

    def _set_velocity(self, *args):
        self.velocities_sent.append(args[8:11])

    @property
    def armed(self):
        return self._armed

    @armed.setter
    def armed(self, value):
        self._armed = value

    def simple_takeoff(self, alt):
        self.target_alt = alt

    def simple_goto(self, location, airspeed=None, groundspeed=None):
        self.gotos.append(location)
        self.lat, self.lon, self.alt = location.lat, location.lon, location.alt

    def close(self):
        self.closed = True

    @property
    def location(self):
        frame = SimpleNamespace(lat=self.lat, lon=self.lon, alt=self.alt)
        return SimpleNamespace(global_relative_frame=frame)

    # Physics
    def tick(self, dt):
        if not self._armed:
            return
        if self.mode.name in ("LAND", "RTL"):
            self.alt = max(0.0, self.alt - 2 * dt)
            if self.alt == 0:
                self._armed = False
        elif self.mode.name == "AUTO" and self.commands.next < self.commands.count:
            self.commands.next += 1
        elif self.mode.name == "GUIDED":
            if self.target_alt is not None and self.can_climb:
                self.alt = min(self.target_alt, self.alt + 2 * dt)
            elif self.velocities_sent:
                north, east, down = self.velocities_sent[-1]
                self.lat, self.lon = geo.offset(self.lat, self.lon, north * dt, east * dt)
                self.alt = max(0.0, self.alt - down * dt)


@pytest.fixture
def clock(monkeypatch):
    fake = FakeClock()
    monkeypatch.setattr(time, "sleep", fake.sleep)
    monkeypatch.setattr(time, "monotonic", fake.monotonic)
    return fake


@pytest.fixture
def vehicle(clock):
    fake = FakeVehicle()
    clock.vehicles.append(fake)
    return fake


@pytest.fixture
def airborne(vehicle):
    """A vehicle hovering at 10 m in GUIDED."""
    vehicle.commands.download()
    vehicle.armed = True
    vehicle.alt = 10.0
    vehicle.mode = SimpleNamespace(name="GUIDED")
    return vehicle


@pytest.fixture
def config():
    lat, lon = HOME
    return MissionConfig(
        waypoints=(Waypoint(lat + 0.0003, lon, 10), Waypoint(lat + 0.0003, lon + 0.0003, 12))
    )
