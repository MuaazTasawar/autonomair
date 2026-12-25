"""Waypoint missions using the MAVLink mission protocol."""

import logging
import time
from collections.abc import Sequence
from typing import Any

from pymavlink import mavutil

from autonomair import geo
from autonomair.config import MissionConfig, Waypoint
from autonomair.core.vehicle import load_home, require_mode, set_mode, wait_until
from autonomair.errors import FlightError, PreflightError

log = logging.getLogger(__name__)


class WaypointMission:
    def __init__(self, vehicle: Any, config: MissionConfig) -> None:
        self.vehicle = vehicle
        self.config = config

    def validate(self, waypoints: Sequence[Waypoint]) -> None:
        """Reject a mission that would leave the geofence before any of it is uploaded."""
        if not waypoints:
            raise PreflightError("The mission has no waypoints")
        home = self.vehicle.home_location
        if home is None:
            raise PreflightError("Vehicle has no home position")
        for number, wp in enumerate(waypoints, start=1):
            distance = geo.distance_m(home.lat, home.lon, wp.lat, wp.lon)
            if distance > self.config.geofence_radius:
                raise PreflightError(
                    f"Waypoint {number} is {distance:.0f} m from home, outside the "
                    f"{self.config.geofence_radius:.0f} m geofence"
                )
            if not 0 < wp.alt <= self.config.max_altitude:
                raise PreflightError(f"Waypoint {number} altitude {wp.alt} m is not allowed")

    def build_mission(self, waypoints: Sequence[Waypoint]) -> None:
        """Upload the waypoints followed by a return to launch, and verify the upload."""
        load_home(self.vehicle, self.config.preflight_timeout)
        self.validate(waypoints)

        # Slot 0 is home. DroneKit keeps the downloaded one across clear(), so adding
        # another here would be flown as a real waypoint at ground level.
        commands = self.vehicle.commands
        commands.clear()
        for wp in waypoints:
            commands.add(
                self._command(mavutil.mavlink.MAV_CMD_NAV_WAYPOINT, wp.lat, wp.lon, wp.alt)
            )
        commands.add(self._command(mavutil.mavlink.MAV_CMD_NAV_RETURN_TO_LAUNCH, 0, 0, 0))
        commands.upload(timeout=30)

        commands.download()
        commands.wait_ready(timeout=30)
        expected = len(waypoints) + 1
        if commands.count != expected:
            raise FlightError(f"Mission upload failed: {commands.count} of {expected} items stored")
        log.info("Uploaded and verified %d waypoints", len(waypoints))

    def execute(self) -> None:
        """Fly the uploaded mission in AUTO until its final return to launch begins."""
        commands = self.vehicle.commands
        final = commands.count
        if final == 0:
            raise FlightError("No mission has been uploaded")

        # A finished mission leaves the index at its end, which would look like instant success.
        commands.next = 1
        wait_until(lambda: commands.next <= 1, 10, "Vehicle did not rewind the mission")
        set_mode(self.vehicle, "AUTO")

        current = commands.next
        last_progress = time.monotonic()
        while current < final:
            require_mode(self.vehicle, "AUTO", link_timeout=self.config.link_timeout)
            if not self.vehicle.armed:
                raise FlightError("Vehicle disarmed during the mission")
            if commands.next != current:
                current = commands.next
                last_progress = time.monotonic()
                log.info("Mission item %d of %d", current, final)
            elif time.monotonic() - last_progress > self.config.waypoint_timeout:
                raise FlightError(f"No progress past mission item {current} of {final}")
            time.sleep(0.25)
        log.info("All waypoints reached")

    def goto(self, lat: float, lon: float, alt: float | None = None) -> None:
        """Start flying to one coordinate in GUIDED. Does not wait for arrival."""
        from dronekit import LocationGlobalRelative

        target = Waypoint(lat, lon, self.config.default_altitude if alt is None else alt)
        self.validate([target])
        require_mode(self.vehicle, "GUIDED", link_timeout=self.config.link_timeout)
        self.vehicle.simple_goto(
            LocationGlobalRelative(target.lat, target.lon, target.alt),
            airspeed=self.config.default_airspeed,
        )

    def _command(self, command: int, lat: float, lon: float, alt: float) -> Any:
        from dronekit import Command

        return Command(
            *(0, 0, 0),
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT,
            command,
            *(0, 1),  # not current; continue to the next item automatically
            *(0, 0, 0, 0),
            *(lat, lon, alt),
        )
