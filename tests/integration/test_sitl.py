"""Flights in a real ArduPilot simulator. Run with ``pytest -m sitl``."""

import dataclasses
import time
from pathlib import Path

import pytest

from autonomair import config as config_module
from autonomair import geo, missions, simulator
from autonomair.core import SafetyMonitor
from autonomair.core.vehicle import connect_vehicle, load_home
from autonomair.errors import MissionAborted
from autonomair.vision import SimulatedCamera

pytestmark = pytest.mark.sitl

CONFIG = config_module.load(Path(__file__).parents[2] / "config" / "mission_params.json")
SPEEDUP = 5
FIRST_INSTANCE = 10  # away from the instances the CLI uses


@pytest.fixture
def vehicle():
    # One simulator per test: its battery really drains and would trip the failsafe.
    with simulator.sitl(FIRST_INSTANCE, SPEEDUP) as address:
        vehicle = connect_vehicle(address)
        yield vehicle
        vehicle.close()


def test_takeoff_at_normal_speed():
    # The other tests run faster than real time, which hides delays such as the pause in
    # heartbeats while the vehicle arms.
    with simulator.sitl(FIRST_INSTANCE, speedup=1) as address:
        vehicle = connect_vehicle(address)
        try:
            missions.takeoff_and_land(vehicle, CONFIG, simulation=True)
            assert not vehicle.armed
        finally:
            vehicle.close()


@pytest.fixture
def modes(vehicle):
    """Every mode the autopilot reports during a test, without repeats."""
    seen = []

    def listener(_, name, mode):
        if not seen or seen[-1] != mode.name:
            seen.append(mode.name)

    vehicle.add_attribute_listener("mode", listener)
    yield seen
    vehicle.remove_attribute_listener("mode", listener)


@pytest.fixture
def peak(vehicle):
    """Highest altitude, lowest altitude between waypoints, and furthest mission item."""
    seen = {"max": 0.0, "auto_min": float("inf"), "item": 0}

    def listener(_, name, location):
        alt = location.alt or 0.0
        seen["max"] = max(seen["max"], alt)
        seen["item"] = max(seen["item"], vehicle.commands.next)
        if vehicle.mode.name == "AUTO" and vehicle.commands.next <= len(CONFIG.waypoints):
            seen["auto_min"] = min(seen["auto_min"], alt)

    vehicle.add_attribute_listener("location.global_relative_frame", listener)
    yield seen
    vehicle.remove_attribute_listener("location.global_relative_frame", listener)


def test_takeoff_and_land(vehicle, modes, peak):
    missions.takeoff_and_land(vehicle, CONFIG, simulation=True)
    assert not vehicle.armed
    assert peak["max"] == pytest.approx(CONFIG.takeoff_altitude, abs=1)
    assert modes[-1] == "LAND"


def test_waypoint_mission_can_be_repeated(vehicle, modes, peak):
    for _ in range(2):
        peak["item"] = 0
        missions.waypoints(vehicle, CONFIG, simulation=True)
        assert not vehicle.armed
        assert peak["item"] == len(CONFIG.waypoints) + 1
    assert peak["max"] >= 13  # reached the 15 m waypoint
    assert peak["auto_min"] > 7  # and never dived to a ground-level one
    assert "AUTO" in modes


@pytest.mark.parametrize("offset", [(4, 3), (-4, 2)])
def test_precision_landing_hits_the_pad(vehicle, offset):
    load_home(vehicle, 60)
    home = vehicle.home_location
    pad = geo.offset(home.lat, home.lon, *offset)
    assert missions.precision_landing(
        vehicle,
        CONFIG,
        lambda v: SimulatedCamera(v, pad, CONFIG.camera_hfov_deg),
        simulation=True,
    )
    here = vehicle.location.global_relative_frame
    assert geo.distance_m(here.lat, here.lon, *pad) < 1.0


def test_geofence_ends_the_mission_and_brings_it_home(vehicle, monkeypatch):
    # The waypoints are inside the validated fence; the monitor enforces a tighter one.
    tight = dataclasses.replace(CONFIG, geofence_radius=25)
    original = SafetyMonitor.__init__
    monkeypatch.setattr(
        SafetyMonitor, "__init__", lambda self, v, c, **kw: original(self, v, tight, **kw)
    )
    with pytest.raises(MissionAborted, match="RTL"):
        missions.waypoints(vehicle, CONFIG, simulation=True)
    assert not vehicle.armed
    here, home = vehicle.location.global_relative_frame, vehicle.home_location
    assert geo.distance_m(here.lat, here.lon, home.lat, home.lon) < 5


def test_low_battery_ends_the_mission(vehicle, monkeypatch):
    # The simulated battery starts full, so raise the threshold instead of draining it.
    cautious = dataclasses.replace(CONFIG, battery_failsafe_percent=97)
    with pytest.raises(MissionAborted, match="RTL"):
        missions.waypoints(vehicle, cautious, simulation=True, hover=60)
    assert not vehicle.armed


def test_swarm(monkeypatch):
    from contextlib import ExitStack

    from autonomair.swarm import SwarmCoordinator

    closest = []
    original = SwarmCoordinator.status

    def status(self):
        frames = [v.location.global_relative_frame for v in self.vehicles]
        closest.append(
            min(
                geo.distance_m(a.lat, a.lon, b.lat, b.lon)
                for i, a in enumerate(frames)
                for b in frames[i + 1 :]
            )
        )
        return original(self)

    monkeypatch.setattr(SwarmCoordinator, "status", status)
    with ExitStack() as stack:
        addresses = [
            stack.enter_context(simulator.sitl(FIRST_INSTANCE + 1 + i, SPEEDUP)) for i in range(3)
        ]
        started = time.monotonic()
        missions.swarm(addresses, CONFIG, simulation=True, hold=6)
        assert time.monotonic() - started > 4 * 6
    assert len(closest) == 4
    assert min(closest) > CONFIG.formation_spacing * 0.8
