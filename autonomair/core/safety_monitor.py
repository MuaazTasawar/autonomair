"""Background watchdog that sends the vehicle home when a safety limit is crossed."""

import logging
import math
import threading
from collections.abc import Callable
from types import TracebackType
from typing import Any

from autonomair import geo
from autonomair.config import MissionConfig
from autonomair.core.vehicle import send_mode

log = logging.getLogger(__name__)

SEVERITY = {"RTL": 1, "LAND": 2}


class SafetyMonitor:
    """Watches battery, geofence, altitude and link while the vehicle is armed.

    A breach requests RTL (or LAND when the battery is critical) and repeats the request
    until the vehicle confirms it. After that a pilot may take over: the same breach is
    not enforced twice in one flight, only a more severe one.
    """

    def __init__(self, vehicle: Any, config: MissionConfig, interval: float = 0.5) -> None:
        self.vehicle = vehicle
        self.config = config
        self.interval = interval
        self.reason: str | None = None
        self._action: str | None = None
        self._confirmed = False
        self._active_warnings: set[str] = set()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    def start(self) -> None:
        if self._thread is not None:
            raise RuntimeError("Safety monitor is already running")
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, name="safety-monitor", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=5)
            self._thread = None

    def __enter__(self) -> "SafetyMonitor":
        self.start()
        return self

    def __exit__(
        self,
        exc_type: type[BaseException] | None,
        exc: BaseException | None,
        traceback: TracebackType | None,
    ) -> None:
        self.stop()

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def _run(self) -> None:
        while not self._stop.is_set():
            self.check_once()
            self._stop.wait(self.interval)

    def check_once(self) -> None:
        if not self.vehicle.armed:
            self.reason = self._action = None
            self._confirmed = False
            return
        # Each check is isolated so that one failing sensor cannot disable the others.
        checks: tuple[Callable[[], None], ...] = (
            self._check_link,
            self._check_battery,
            self._check_geofence,
            self._check_altitude,
            self._enforce,
        )
        for check in checks:
            try:
                check()
            except Exception:
                log.exception("Safety check %s failed", check.__name__)

    def _check_link(self) -> None:
        age = self.vehicle.last_heartbeat
        lost = age is not None and age > self.config.link_timeout
        # Nothing can be commanded without a link; the autopilot's own failsafe takes over.
        self._warn("link", lost, "No heartbeat from the vehicle")

    def _check_battery(self) -> None:
        level = self.vehicle.battery.level
        unknown = level is None or level < 0  # MAVLink reports -1 when it cannot measure
        self._warn("battery", unknown, "Battery level unknown; battery failsafe is inactive")
        if unknown:
            return
        if level <= self.config.battery_critical_percent:
            self._request("LAND", f"battery critical at {level}%")
        elif level <= self.config.battery_failsafe_percent:
            self._request("RTL", f"battery low at {level}%")

    def _check_geofence(self) -> None:
        home = self.vehicle.home_location
        here = self.vehicle.location.global_relative_frame
        unknown = home is None or here.lat is None or here.lon is None
        self._warn("position", unknown, "Position or home unknown; geofence is inactive")
        if unknown:
            return
        distance = geo.distance_m(home.lat, home.lon, here.lat, here.lon)
        if distance > self.config.geofence_radius:
            self._request("RTL", f"geofence breached at {distance:.0f} m from home")

    def _check_altitude(self) -> None:
        alt = self.vehicle.location.global_relative_frame.alt
        unknown = alt is None or not math.isfinite(alt)
        self._warn("altitude", unknown, "Altitude unknown; altitude limit is inactive")
        # One metre of slack so that hovering at the limit is not a breach.
        if not unknown and alt > self.config.max_altitude + 1:
            self._request("RTL", f"altitude limit exceeded at {alt:.0f} m")

    def _request(self, action: str, reason: str) -> None:
        if self._action is not None and SEVERITY[action] <= SEVERITY[self._action]:
            return
        log.critical("FAILSAFE %s: %s", action, reason)
        self._action, self.reason, self._confirmed = action, reason, False

    def _enforce(self) -> None:
        if self._action is None or self._confirmed:
            return
        mode = self.vehicle.mode.name
        if SEVERITY.get(mode, 0) >= SEVERITY[self._action]:
            self._confirmed = True
            log.warning("Failsafe confirmed: vehicle is in %s", mode)
        else:
            send_mode(self.vehicle, self._action)

    def _warn(self, key: str, active: bool, message: str) -> None:
        """Log a condition once when it starts and once when it clears."""
        if active and key not in self._active_warnings:
            self._active_warnings.add(key)
            log.error(message)
        elif not active and key in self._active_warnings:
            self._active_warnings.remove(key)
            log.info("Cleared: %s", message)
