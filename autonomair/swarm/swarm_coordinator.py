"""Connects several vehicles and flies them as one group."""

import logging
import time
from collections.abc import Callable, Sequence
from concurrent.futures import ThreadPoolExecutor
from typing import Any

from autonomair import geo
from autonomair.config import MissionConfig
from autonomair.core.safety_monitor import SafetyMonitor
from autonomair.core.takeoff_land import TakeoffLand
from autonomair.core.vehicle import connect_vehicle, require_mode
from autonomair.errors import FlightError, MissionAborted
from autonomair.swarm import formation_controller

log = logging.getLogger(__name__)

Action = Callable[[int], None]


class SwarmCoordinator:
    """Drones fly at staggered altitudes so that paths may cross between formations."""

    def __init__(self, config: MissionConfig, *, simulation: bool) -> None:
        self.config = config
        self.simulation = simulation
        self.vehicles: list[Any] = []
        self._monitors: list[SafetyMonitor] = []
        self._flights: list[TakeoffLand] = []
        self._base_altitude = config.takeoff_altitude

    def connect_all(self, connections: Sequence[str]) -> None:
        """Connect to every drone, or to none."""
        try:
            for connection in connections:
                self.add(connect_vehicle(connection))
        except BaseException:
            self.disconnect_all()
            raise

    def add(self, vehicle: Any) -> None:
        index = len(self.vehicles)
        step = index * self.config.formation_altitude_step
        monitor = SafetyMonitor(vehicle, self.config)
        self.vehicles.append(vehicle)
        self._monitors.append(monitor)
        self._flights.append(
            TakeoffLand(
                vehicle,
                self.config,
                simulation=self.simulation,
                rtl_altitude=self.config.rtl_altitude + step,
            )
        )
        monitor.start()

    def disconnect_all(self) -> None:
        for monitor in self._monitors:
            monitor.stop()
        for vehicle in self.vehicles:
            try:
                vehicle.close()
            except Exception:
                log.exception("Could not close a vehicle connection")
        self.vehicles, self._monitors, self._flights = [], [], []

    def takeoff_all(self, altitude: float | None = None) -> None:
        self._base_altitude = self.config.takeoff_altitude if altitude is None else altitude
        self._each("take off", lambda i: self._flights[i].arm_and_takeoff(self._altitude(i)))

    def fly_formation(self, formation: str, duration: float = 30) -> None:
        """Form up around the lead, which stays put, then hold for ``duration`` seconds."""
        from dronekit import LocationGlobalRelative

        if not self.vehicles:
            raise FlightError("The swarm has no vehicles")
        lead = self.vehicles[0]
        here = lead.location.global_relative_frame
        # Fixed for the whole hold: a wobbling heading would swing the outer drones around.
        targets = formation_controller.positions(
            formation,
            len(self.vehicles),
            self.config.formation_spacing,
            here.lat,
            here.lon,
            lead.heading or 0,
        )
        log.info("Forming %s", formation)
        end = None  # set once every drone has arrived
        deadline = time.monotonic() + self.config.waypoint_timeout
        while True:
            for index, vehicle in enumerate(self.vehicles):
                try:
                    require_mode(vehicle, "GUIDED", link_timeout=self.config.link_timeout)
                except (FlightError, MissionAborted) as exc:
                    raise FlightError(f"Drone {index} left the formation: {exc}") from exc
                lat, lon = targets[index]
                vehicle.simple_goto(LocationGlobalRelative(lat, lon, self._altitude(index)))
            now = time.monotonic()
            if end is None and self._in_position(targets):
                log.info("In position; holding %s for %.0f s", formation, duration)
                end = now + duration
            if end is None and now >= deadline:
                raise FlightError(f"The swarm did not reach the {formation} formation in time")
            if end is not None and now >= end:
                return
            time.sleep(1)

    def _in_position(self, targets: Sequence[tuple[float, float]]) -> bool:
        frames = [vehicle.location.global_relative_frame for vehicle in self.vehicles]
        return all(
            geo.distance_m(frame.lat, frame.lon, *target) <= self.config.waypoint_acceptance_radius
            for frame, target in zip(frames, targets, strict=True)
        )

    def land_all(self) -> None:
        self._each("land", lambda i: self._flights[i].land())

    def rtl_all(self) -> None:
        """Bring back every drone that is still flying, one altitude layer each."""
        self._each("return", self._return_one)

    def status(self) -> list[dict[str, Any]]:
        return [
            {
                "drone": index,
                "mode": vehicle.mode.name,
                "alt": vehicle.location.global_relative_frame.alt,
                "battery": vehicle.battery.level,
                "armed": vehicle.armed,
            }
            for index, vehicle in enumerate(self.vehicles)
        ]

    def _altitude(self, index: int) -> float:
        return self._base_altitude + index * self.config.formation_altitude_step

    def _return_one(self, index: int) -> None:
        vehicle = self.vehicles[index]
        if not vehicle.armed:
            return
        if vehicle.mode.name in ("RTL", "LAND"):  # its own failsafe got there first
            self._flights[index].wait_until_landed()
        else:
            self._flights[index].return_to_launch()

    def _each(self, verb: str, action: Action) -> None:
        """Run an action on all drones at once, and report every failure."""
        if not self.vehicles:
            raise FlightError("The swarm has no vehicles")
        with ThreadPoolExecutor(max_workers=len(self.vehicles)) as pool:
            futures = [pool.submit(action, index) for index in range(len(self.vehicles))]
        failures = [
            f"drone {index}: {future.exception()}"
            for index, future in enumerate(futures)
            if future.exception()
        ]
        if failures:
            raise FlightError(f"Could not {verb} all drones ({'; '.join(failures)})")
