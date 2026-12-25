import itertools
import math
from types import SimpleNamespace

import pytest

from autonomair.errors import FlightError
from autonomair.swarm import SwarmCoordinator
from autonomair.swarm import formation_controller as formations


@pytest.mark.parametrize("name", formations.FORMATIONS)
@pytest.mark.parametrize("count", range(1, 11))
def test_formation_invariants(name, count):
    result = formations.offsets(name, count, 10)
    assert len(result) == count
    assert result[0] == pytest.approx((0, 0))  # the lead never moves
    for a, b in itertools.combinations(result, 2):
        assert math.dist(a, b) >= 10 - 1e-6


def test_v_shape_is_symmetric():
    assert formations.offsets("v_shape", 5, 10) == [
        (0, 0),
        (-10, 10),
        (-10, -10),
        (-20, 20),
        (-20, -20),
    ]


def test_line_trails_behind_the_heading():
    lat, lon = formations.positions("line", 2, 10, 0, 0, heading_deg=90)[1]
    assert lat == pytest.approx(0, abs=1e-9)
    assert lon < 0  # facing east, so behind is west


@pytest.mark.parametrize(("name", "count"), [("hexagon", 3), ("line", 0)])
def test_invalid_formations(name, count):
    with pytest.raises(ValueError):
        formations.offsets(name, count, 10)


class StubFlight:
    """Stands in for TakeoffLand, which test_core covers."""

    def __init__(self, vehicle, fail=False):
        self.vehicle, self.fail, self.calls = vehicle, fail, []

    def arm_and_takeoff(self, altitude):
        if self.fail:
            raise FlightError("motor problem")
        self.calls.append(altitude)
        self.vehicle.armed = True
        self.vehicle.mode = SimpleNamespace(name="GUIDED")

    def return_to_launch(self):
        self.calls.append("rtl")

    def wait_until_landed(self):
        self.calls.append("wait")


@pytest.fixture
def swarm(clock, config, monkeypatch):
    from conftest import FakeVehicle

    from autonomair.core import SafetyMonitor

    monkeypatch.setattr(SafetyMonitor, "start", lambda self: None)
    swarm = SwarmCoordinator(config, simulation=True)
    for _ in range(3):
        swarm.add(FakeVehicle())
    swarm._flights = [StubFlight(vehicle) for vehicle in swarm.vehicles]
    return swarm


def test_drones_use_separate_altitudes(swarm):
    swarm.takeoff_all(10)
    assert [flight.calls for flight in swarm._flights] == [[10], [12], [14]]
    swarm.fly_formation("circle", duration=3)
    assert [vehicle.gotos[-1].alt for vehicle in swarm.vehicles] == [10, 12, 14]


def test_formation_does_not_drift(swarm):
    swarm.takeoff_all(10)
    swarm.fly_formation("circle", duration=10)
    for vehicle in swarm.vehicles:
        assert len({(goto.lat, goto.lon) for goto in vehicle.gotos}) == 1


def test_one_failure_is_reported_with_its_drone(swarm):
    swarm._flights[1].fail = True
    with pytest.raises(FlightError, match="drone 1: motor problem"):
        swarm.takeoff_all(10)


def test_failsafe_on_one_drone_ends_the_formation(swarm):
    swarm.takeoff_all(10)
    swarm.vehicles[2].mode = SimpleNamespace(name="RTL")
    with pytest.raises(FlightError, match="Drone 2 left the formation"):
        swarm.fly_formation("line")


def test_return_skips_parked_and_respects_failsafes(swarm):
    swarm.takeoff_all(10)
    swarm.vehicles[1].armed = False
    swarm.vehicles[2].mode = SimpleNamespace(name="LAND")
    swarm.rtl_all()
    assert [flight.calls[1:] for flight in swarm._flights] == [["rtl"], [], ["wait"]]


def test_failed_connection_closes_the_others(config, monkeypatch, vehicle):
    from autonomair.swarm import swarm_coordinator

    def connect(connection):
        if connection == "bad":
            raise FlightError("nope")
        return vehicle

    monkeypatch.setattr(swarm_coordinator, "connect_vehicle", connect)
    swarm = SwarmCoordinator(config, simulation=True)
    with pytest.raises(FlightError):
        swarm.connect_all(["good", "bad"])
    assert vehicle.closed
    assert swarm.vehicles == []


def test_empty_swarm(config):
    swarm = SwarmCoordinator(config, simulation=True)
    with pytest.raises(FlightError, match="no vehicles"):
        swarm.takeoff_all()
    with pytest.raises(FlightError, match="no vehicles"):
        swarm.fly_formation("line")


def test_status(swarm):
    assert [row["drone"] for row in swarm.status()] == [0, 1, 2]
