from types import SimpleNamespace

import pytest

from autonomair import missions
from autonomair.config import MissionConfig, Waypoint
from autonomair.core import SafetyMonitor
from autonomair.errors import FlightError, MissionAborted, PreflightError


@pytest.fixture(autouse=True)
def no_monitor_thread(monkeypatch):
    # The fake clock never really sleeps, so a real thread would race it.
    monkeypatch.setattr(SafetyMonitor, "start", lambda self: None)


def test_takeoff_and_land(vehicle, config):
    missions.takeoff_and_land(vehicle, config, simulation=True)
    assert vehicle.modes_sent == ["GUIDED", "LAND"]
    assert not vehicle.armed


def test_waypoints_ends_on_the_ground(vehicle, config):
    missions.waypoints(vehicle, config, simulation=True)
    assert vehicle.modes_sent == ["GUIDED", "AUTO", "RTL"]
    assert not vehicle.armed


def test_bad_mission_never_arms(vehicle):
    far = MissionConfig(waypoints=(Waypoint(0, 0, 10),))
    with pytest.raises(PreflightError):
        missions.waypoints(vehicle, far, simulation=True)
    assert vehicle.modes_sent == []


@pytest.mark.parametrize("error", [ValueError("bug"), KeyboardInterrupt(), FlightError("x")])
def test_any_failure_in_flight_returns_home(airborne, config, error):
    with pytest.raises(type(error)):
        with missions.supervised(airborne, config, simulation=True):
            raise error
    assert airborne.modes_sent == ["RTL"]
    assert not airborne.armed


def test_pilot_takeover_is_respected(airborne, config):
    airborne.mode = SimpleNamespace(name="LOITER")
    with pytest.raises(MissionAborted):
        with missions.supervised(airborne, config, simulation=True) as flight:
            flight.hover(5)
    assert airborne.modes_sent == []


def test_failsafe_is_followed_to_the_ground(airborne, config):
    airborne.mode = SimpleNamespace(name="RTL")
    with pytest.raises(MissionAborted):
        with missions.supervised(airborne, config, simulation=True) as flight:
            flight.hover(5)
    assert airborne.modes_sent == []
    assert not airborne.armed


def test_recovery_falls_back_to_land_and_keeps_the_first_error(airborne, config):
    airborne.accept_modes = False
    with pytest.raises(ValueError, match="original"):
        with missions.supervised(airborne, config, simulation=True):
            raise ValueError("original")
    assert {"RTL", "LAND"} == set(airborne.modes_sent)


def test_missing_camera_never_flies(vehicle, config):
    def no_camera(vehicle):
        raise FlightError("no camera")

    with pytest.raises(FlightError, match="no camera"):
        missions.precision_landing(vehicle, config, no_camera, simulation=True)
    assert vehicle.modes_sent == []


def test_swarm_comes_home_when_a_formation_fails(config, monkeypatch):
    calls = []

    class Coordinator:
        def __init__(self, config, simulation): ...
        def connect_all(self, connections): ...

        def takeoff_all(self):
            calls.append("takeoff")

        def fly_formation(self, name, hold):
            raise FlightError("drone 1 left")

        def rtl_all(self):
            calls.append("rtl")

        def disconnect_all(self):
            calls.append("disconnect")

    monkeypatch.setattr(missions, "SwarmCoordinator", Coordinator)
    with pytest.raises(FlightError, match="drone 1 left"):
        missions.swarm(["a"], config, simulation=True)
    assert calls == ["takeoff", "rtl", "disconnect"]
