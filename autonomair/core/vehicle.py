"""Low-level vehicle commands shared by every flight module.

Modes are sent as raw MAVLink ``SET_MODE`` because DroneKit's own setter is unreliable
over TCP. Every blocking helper has a deadline and raises instead of carrying on.
"""

import logging
import math
import time
from collections.abc import Callable
from typing import Any

from pymavlink import mavutil

from autonomair.config import MissionConfig
from autonomair.errors import FlightError, LinkLostError, MissionAborted, PreflightError

log = logging.getLogger(__name__)

COPTER_MODES = {"AUTO": 3, "GUIDED": 4, "RTL": 6, "LAND": 9}

# SET_POSITION_TARGET type mask: use the velocity fields only.
VELOCITY_ONLY = 0b0000111111000111


def connect_vehicle(connection: str, timeout: float = 60) -> Any:
    import dronekit

    log.info("Connecting to %s", connection)
    try:
        vehicle = dronekit.connect(connection, wait_ready=True, timeout=timeout)
    except Exception as exc:  # dronekit raises many unrelated types here
        raise PreflightError(f"Cannot connect to {connection}: {exc}") from exc
    log.info("Connected: mode=%s", vehicle.mode.name)
    return vehicle


def altitude(vehicle: Any) -> float:
    """Metres above home. Unknown altitude is an error, never zero."""
    alt = vehicle.location.global_relative_frame.alt
    if alt is None or not math.isfinite(alt):
        raise FlightError("Vehicle altitude is unknown")
    return float(alt)


def send_mode(vehicle: Any, mode: str) -> None:
    """Request a mode once, without waiting for it to take effect."""
    vehicle._master.mav.set_mode_send(
        vehicle._master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        COPTER_MODES[mode],
    )


def set_mode(vehicle: Any, mode: str, timeout: float = 15) -> None:
    """Request a mode until the vehicle reports it."""
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        send_mode(vehicle, mode)
        for _ in range(10):
            if vehicle.mode.name == mode:
                log.info("Mode %s confirmed", mode)
                return
            time.sleep(0.1)
    raise FlightError(f"Vehicle did not enter {mode} in {timeout:.0f}s (still {vehicle.mode.name})")


def require_mode(vehicle: Any, *allowed: str, link_timeout: float) -> None:
    """Stop the caller if the link is lost or something else took control."""
    age = vehicle.last_heartbeat
    if age is not None and age > link_timeout:
        raise LinkLostError(f"No heartbeat for {age:.1f}s")
    mode = vehicle.mode.name
    if mode not in allowed:
        raise MissionAborted(f"Mode changed to {mode} (expected {' or '.join(allowed)})")


def send_velocity(vehicle: Any, north: float, east: float, down: float) -> None:
    """Velocity setpoint in m/s. ArduCopter stops by itself if these stop arriving."""
    vehicle._master.mav.set_position_target_local_ned_send(
        0,
        vehicle._master.target_system,
        vehicle._master.target_component,
        mavutil.mavlink.MAV_FRAME_LOCAL_NED,
        VELOCITY_ONLY,
        *(0, 0, 0),
        *(north, east, down),
        *(0, 0, 0),
        *(0, 0),
    )


def set_parameter(vehicle: Any, name: str, value: float) -> None:
    if not vehicle.parameters.set(name, value, retries=5, wait_ready=True):
        raise PreflightError(f"Vehicle did not accept parameter {name}={value}")


def load_home(vehicle: Any, timeout: float) -> None:
    """Fetch the home position, which DroneKit leaves unset until commands are downloaded.

    Without it the geofence cannot be evaluated, so a missing home is an error.
    """
    deadline = time.monotonic() + timeout
    while True:
        vehicle.commands.download()
        vehicle.commands.wait_ready(timeout=timeout)
        if vehicle.home_location is not None:
            return
        if time.monotonic() > deadline:
            raise PreflightError("Vehicle has no home position; the geofence cannot work")
        time.sleep(1)


def preflight(
    vehicle: Any, config: MissionConfig, *, simulation: bool, rtl_altitude: float | None = None
) -> None:
    """Bring a parked vehicle to a state where it may arm, or raise."""
    if vehicle.armed:
        raise PreflightError("Vehicle is already armed")

    if simulation:
        # The simulator has no RC transmitter, so its throttle failsafe would end every
        # flight. Real vehicles keep all of their own checks and failsafes.
        for name in ("ARMING_CHECK", "FS_THR_ENABLE", "FS_GCS_ENABLE"):
            set_parameter(vehicle, name, 0)

    deadline = time.monotonic() + config.preflight_timeout
    while not vehicle.is_armable:
        if time.monotonic() > deadline:
            raise PreflightError("Vehicle is not armable (check GPS fix and EKF)")
        time.sleep(0.5)

    level = vehicle.battery.level
    if level is not None and 0 <= level <= config.battery_failsafe_percent:
        hint = "; restart the simulator for a full one" if simulation else ""
        raise PreflightError(f"Battery at {level}% is too low to take off{hint}")

    load_home(vehicle, config.preflight_timeout)
    centimetres = 100
    set_parameter(vehicle, "RTL_ALT", (rtl_altitude or config.rtl_altitude) * centimetres)
    set_parameter(vehicle, "WPNAV_RADIUS", config.waypoint_acceptance_radius * centimetres)
    log.info("Preflight complete")


def wait_until(
    condition: Callable[[], bool],
    timeout: float,
    failure: str,
    guard: Callable[[], None] = lambda: None,
    interval: float = 0.25,
) -> None:
    """Poll ``condition``, running ``guard`` first each time so aborts win over success."""
    deadline = time.monotonic() + timeout
    while True:
        guard()
        if condition():
            return
        if time.monotonic() > deadline:
            raise FlightError(failure)
        time.sleep(interval)
