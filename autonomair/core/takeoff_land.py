"""Arming, takeoff, hover, landing and return to launch."""

import logging
import time
from typing import Any

from autonomair.config import MissionConfig
from autonomair.core.vehicle import altitude, preflight, require_mode, set_mode, wait_until
from autonomair.errors import FlightError

log = logging.getLogger(__name__)

ARMING_TIMEOUT = 30


class TakeoffLand:
    def __init__(
        self,
        vehicle: Any,
        config: MissionConfig,
        *,
        simulation: bool,
        rtl_altitude: float | None = None,
    ) -> None:
        self.vehicle = vehicle
        self.config = config
        self.simulation = simulation
        self.rtl_altitude = rtl_altitude

    def arm_and_takeoff(self, target_altitude: float | None = None) -> None:
        target = self.config.takeoff_altitude if target_altitude is None else target_altitude
        if not 0 < target <= self.config.max_altitude:
            raise ValueError(f"Takeoff altitude must be in (0, {self.config.max_altitude}] m")

        preflight(
            self.vehicle, self.config, simulation=self.simulation, rtl_altitude=self.rtl_altitude
        )
        set_mode(self.vehicle, "GUIDED")

        self.vehicle.armed = True
        # ArduCopter calibrates its sensors while arming and sends no heartbeat for several
        # seconds. It is still on the ground, so only the arming deadline applies here.
        wait_until(
            lambda: self.vehicle.armed,
            ARMING_TIMEOUT,
            "Vehicle refused to arm",
            lambda: require_mode(self.vehicle, "GUIDED", link_timeout=ARMING_TIMEOUT),
        )
        log.info("Armed; climbing to %.1f m", target)

        # The first takeoff command can be dropped while the motors spool up, so it is
        # repeated until the vehicle has left the ground.
        resend_at = 0.0

        def reached_target() -> bool:
            nonlocal resend_at
            current = altitude(self.vehicle)
            if current <= 0.3 and time.monotonic() >= resend_at:
                self.vehicle.simple_takeoff(target)
                resend_at = time.monotonic() + 3
            return current >= target * 0.95

        wait_until(
            reached_target,
            self.config.climb_timeout,
            f"Vehicle did not reach {target:.1f} m",
            self._climbing,
        )
        log.info("Reached %.1f m", target)

    def hover(self, duration: float) -> None:
        """Hold position, returning early only by raising if control is lost."""
        end = time.monotonic() + duration
        while time.monotonic() < end:
            self._in_guided()
            time.sleep(0.25)

    def land(self) -> None:
        log.info("Landing")
        set_mode(self.vehicle, "LAND")
        self.wait_until_landed()

    def return_to_launch(self) -> None:
        log.info("Returning to launch")
        set_mode(self.vehicle, "RTL")
        self.wait_until_landed()

    def wait_until_landed(self) -> None:
        """The autopilot disarms itself once it is sure the vehicle is on the ground."""
        wait_until(
            lambda: not self.vehicle.armed,
            self.config.landing_timeout,
            "Vehicle did not land in time",
            lambda: self._require_mode("LAND", "RTL"),
        )
        log.info("Landed and disarmed")

    def _in_guided(self) -> None:
        self._require_mode("GUIDED")

    def _climbing(self) -> None:
        self._in_guided()
        if not self.vehicle.armed:
            raise FlightError("Vehicle disarmed during takeoff")

    def _require_mode(self, *allowed: str) -> None:
        require_mode(self.vehicle, *allowed, link_timeout=self.config.link_timeout)
