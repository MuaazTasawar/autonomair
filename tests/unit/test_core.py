from types import SimpleNamespace

import pytest

from autonomair import geo
from autonomair.config import Waypoint
from autonomair.core import SafetyMonitor, TakeoffLand, WaypointMission
from autonomair.core.vehicle import set_mode
from autonomair.errors import FlightError, LinkLostError, MissionAborted, PreflightError


def set_vehicle_mode(vehicle, name):
    vehicle.mode = SimpleNamespace(name=name)


# --- Takeoff and landing ---------------------------------------------------------


def test_takeoff_then_land(vehicle, config):
    flight = TakeoffLand(vehicle, config, simulation=True)
    flight.arm_and_takeoff(5)
    assert vehicle.armed
    assert vehicle.alt >= 4.75
    flight.hover(2)
    flight.land()
    assert not vehicle.armed
    assert vehicle.modes_sent == ["GUIDED", "LAND"]


def test_silence_while_arming_is_not_a_lost_link(vehicle, config, clock):
    # ArduCopter calibrates its sensors while arming and sends no heartbeat meanwhile.
    calibration = 8.0

    class Calibrating(type(vehicle)):
        arming_since = None

        @property
        def armed(self):
            return self._armed

        @armed.setter
        def armed(self, value):
            self.arming_since = clock.now

        def tick(self, dt):
            if self.arming_since is not None and not self._armed:
                silent = clock.now - self.arming_since
                self._armed = silent >= calibration
                self.last_heartbeat = 0.2 if self._armed else silent
            super().tick(dt)

    vehicle.__class__ = Calibrating
    TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(5)
    assert vehicle.alt >= 4.75


def test_vehicle_that_never_arms_is_an_error(vehicle, config, monkeypatch):
    never = property(lambda self: False, lambda self, value: None)
    monkeypatch.setattr(type(vehicle), "armed", never)
    with pytest.raises(FlightError, match="refused to arm"):
        TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(5)


def test_checks_are_only_disabled_in_simulation(vehicle, config):
    TakeoffLand(vehicle, config, simulation=False).arm_and_takeoff(5)
    assert set(vehicle.parameters) == {"RTL_ALT", "WPNAV_RADIUS"}


def test_simulation_disables_checks_and_applies_rtl_altitude(vehicle, config):
    TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(5)
    assert vehicle.parameters["ARMING_CHECK"] == 0
    assert vehicle.parameters["RTL_ALT"] == 1500


def test_takeoff_loads_home_so_the_geofence_works(vehicle, config):
    TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(5)
    assert vehicle.home_location is not None


@pytest.mark.parametrize(
    ("attribute", "value", "message"),
    [
        ("is_armable", False, "not armable"),
        ("home_on_download", None, "no home position"),
        ("battery", SimpleNamespace(level=15), "too low"),
        ("_armed", True, "already armed"),
    ],
)
def test_preflight_failures_never_arm(vehicle, config, attribute, value, message):
    setattr(vehicle, attribute, value)
    with pytest.raises(PreflightError, match=message):
        TakeoffLand(vehicle, config, simulation=False).arm_and_takeoff()
    assert vehicle.modes_sent == []


@pytest.mark.parametrize("target", [0, -1, 121])
def test_takeoff_altitude_is_bounded(vehicle, config, target):
    with pytest.raises(ValueError, match="Takeoff altitude"):
        TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(target)


def test_failure_to_climb_is_an_error(vehicle, config):
    vehicle.can_climb = False
    with pytest.raises(FlightError, match="did not reach"):
        TakeoffLand(vehicle, config, simulation=True).arm_and_takeoff(5)


def test_mode_that_never_changes_times_out(vehicle):
    vehicle.accept_modes = False
    with pytest.raises(FlightError, match="did not enter RTL"):
        set_mode(vehicle, "RTL")


def test_hover_stops_when_a_failsafe_takes_over(airborne, config):
    set_vehicle_mode(airborne, "RTL")
    with pytest.raises(MissionAborted):
        TakeoffLand(airborne, config, simulation=True).hover(60)


def test_hover_stops_when_link_is_lost(airborne, config):
    airborne.last_heartbeat = 30
    with pytest.raises(LinkLostError):
        TakeoffLand(airborne, config, simulation=True).hover(60)


def test_unknown_altitude_is_not_treated_as_ground(airborne):
    from autonomair.core.vehicle import altitude

    airborne.alt = None
    with pytest.raises(FlightError, match="unknown"):
        altitude(airborne)


# --- Waypoint missions -----------------------------------------------------------


def test_mission_upload_has_no_ground_level_waypoint(airborne, config):
    WaypointMission(airborne, config).build_mission(config.waypoints)
    altitudes = [command.z for command in airborne.commands.uploaded]
    assert altitudes == [10, 12, 0]  # the final 0 belongs to return-to-launch
    assert airborne.commands.uploaded[-1].command == 20


def test_mission_runs_to_completion_twice(airborne, config):
    mission = WaypointMission(airborne, config)
    for _ in range(2):
        mission.build_mission(config.waypoints)
        mission.execute()
        assert airborne.commands.next == 3


def test_failsafe_during_mission_is_not_success(airborne, config):
    mission = WaypointMission(airborne, config)
    mission.build_mission(config.waypoints)
    original = airborne.tick

    def tick(dt):
        original(dt)
        if airborne.commands.next == 2:
            set_vehicle_mode(airborne, "RTL")

    airborne.tick = tick
    with pytest.raises(MissionAborted, match="RTL"):
        mission.execute()


def test_stalled_mission_is_not_success(airborne, config):
    mission = WaypointMission(airborne, config)
    mission.build_mission(config.waypoints)
    airborne.tick = lambda dt: None
    with pytest.raises(FlightError, match="No progress"):
        mission.execute()


@pytest.mark.parametrize("bad", [Waypoint(0, 0, 10), Waypoint(-35.363261, 149.16523, 500)])
def test_waypoint_outside_limits_is_never_uploaded(airborne, config, bad):
    with pytest.raises(PreflightError, match="Waypoint 1"):
        WaypointMission(airborne, config).build_mission([bad])
    assert airborne.commands.uploaded == []


def test_empty_mission_is_rejected(airborne, config):
    with pytest.raises(PreflightError, match="no waypoints"):
        WaypointMission(airborne, config).build_mission([])


def test_goto_respects_geofence(airborne, config):
    mission = WaypointMission(airborne, config)
    mission.goto(-35.3633, 149.1652)
    assert airborne.gotos[-1].alt == config.default_altitude
    with pytest.raises(PreflightError):
        mission.goto(0, 0)


# --- Safety monitor --------------------------------------------------------------


def test_healthy_flight_is_left_alone(airborne, config):
    monitor = SafetyMonitor(airborne, config)
    monitor.check_once()
    assert monitor.reason is None
    assert airborne.modes_sent == []


@pytest.mark.parametrize(("level", "mode"), [(20, "RTL"), (10, "LAND"), (0, "LAND")])
def test_battery_failsafe(airborne, config, level, mode):
    airborne.battery.level = level
    SafetyMonitor(airborne, config).check_once()
    assert airborne.modes_sent == [mode]


@pytest.mark.parametrize("level", [None, -1])
def test_unknown_battery_is_not_empty(airborne, config, level):
    airborne.battery.level = level
    SafetyMonitor(airborne, config).check_once()
    assert airborne.modes_sent == []


def test_geofence_failsafe(airborne, config):
    airborne.lat, airborne.lon = geo.offset(airborne.lat, airborne.lon, 501, 0)
    monitor = SafetyMonitor(airborne, config)
    monitor.check_once()
    assert airborne.modes_sent == ["RTL"]
    assert "geofence" in monitor.reason


def test_altitude_failsafe(airborne, config):
    airborne.alt = 125
    SafetyMonitor(airborne, config).check_once()
    assert airborne.modes_sent == ["RTL"]


def test_failsafe_repeats_until_confirmed_then_yields_to_the_pilot(airborne, config):
    airborne.battery.level = 15
    airborne.accept_modes = False
    monitor = SafetyMonitor(airborne, config)
    monitor.check_once()
    monitor.check_once()
    assert airborne.modes_sent == ["RTL", "RTL"]

    airborne.accept_modes = True
    monitor.check_once()
    monitor.check_once()  # sees RTL and marks it confirmed
    set_vehicle_mode(airborne, "GUIDED")  # pilot takes over
    monitor.check_once()
    assert airborne.modes_sent == ["RTL"] * 3

    airborne.battery.level = 5  # a worse condition is still enforced
    monitor.check_once()
    assert airborne.modes_sent[-1] == "LAND"


def test_failsafe_does_not_interrupt_a_landing(airborne, config):
    set_vehicle_mode(airborne, "LAND")
    airborne.battery.level = 15
    SafetyMonitor(airborne, config).check_once()
    assert airborne.modes_sent == []


def test_one_broken_sensor_does_not_disable_other_checks(airborne, config):
    airborne.battery = None
    airborne.alt = 200
    SafetyMonitor(airborne, config).check_once()
    assert airborne.modes_sent == ["RTL"]


def test_parked_vehicle_is_not_commanded(vehicle, config):
    vehicle.battery.level = 5
    SafetyMonitor(vehicle, config).check_once()
    assert vehicle.modes_sent == []


def test_warnings_are_logged_once(airborne, config, caplog):
    airborne.last_heartbeat = 60
    monitor = SafetyMonitor(airborne, config)
    for _ in range(5):
        monitor.check_once()
    assert caplog.text.count("No heartbeat") == 1


def test_monitor_thread_lifecycle(vehicle, config):
    monitor = SafetyMonitor(vehicle, config, interval=0.01)
    with monitor:
        assert monitor.running
        with pytest.raises(RuntimeError):
            monitor.start()
    assert not monitor.running
