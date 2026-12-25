"""Complete missions. Each one ends with the vehicle on the ground, even when it fails."""

import logging
from collections.abc import Callable, Iterator
from contextlib import contextmanager
from typing import Any

from autonomair.config import MissionConfig
from autonomair.core import SafetyMonitor, TakeoffLand, WaypointMission
from autonomair.core.vehicle import set_mode
from autonomair.errors import FlightError, MissionAborted
from autonomair.swarm import SwarmCoordinator
from autonomair.swarm.formation_controller import FORMATIONS
from autonomair.vision.cameras import Camera

log = logging.getLogger(__name__)

FAILSAFE_MODES = ("RTL", "LAND")


@contextmanager
def supervised(vehicle: Any, config: MissionConfig, *, simulation: bool) -> Iterator[TakeoffLand]:
    """Fly with the safety monitor running, and bring the vehicle home on any failure."""
    flight = TakeoffLand(vehicle, config, simulation=simulation)
    with SafetyMonitor(vehicle, config):
        try:
            yield flight
        except BaseException as exc:  # includes Ctrl+C, which must not abandon a flying drone
            _recover(vehicle, flight, exc)
            raise


def _recover(vehicle: Any, flight: TakeoffLand, cause: BaseException) -> None:
    if not vehicle.armed:
        return
    if vehicle.mode.name not in FAILSAFE_MODES:
        if isinstance(cause, MissionAborted):
            log.warning("Vehicle is in %s under someone else's control", vehicle.mode.name)
            return
        log.error("Mission failed in flight (%r); returning to launch", cause)
        for mode in FAILSAFE_MODES:
            try:
                set_mode(vehicle, mode)
                break
            except FlightError as exc:
                log.error("%s", exc)
    try:
        flight.wait_until_landed()
    except (FlightError, MissionAborted) as exc:
        log.error("Could not confirm the landing: %s", exc)


def takeoff_and_land(vehicle: Any, config: MissionConfig, *, simulation: bool) -> None:
    with supervised(vehicle, config, simulation=simulation) as flight:
        flight.arm_and_takeoff()
        flight.hover(5)
        flight.land()


def waypoints(vehicle: Any, config: MissionConfig, *, simulation: bool, hover: float = 0) -> None:
    with supervised(vehicle, config, simulation=simulation) as flight:
        mission = WaypointMission(vehicle, config)
        mission.build_mission(config.waypoints)  # on the ground, so a bad mission never flies
        flight.arm_and_takeoff()
        flight.hover(hover)
        mission.execute()
        flight.return_to_launch()


def precision_landing(
    vehicle: Any,
    config: MissionConfig,
    open_camera: Callable[[Any], Camera],
    *,
    simulation: bool,
    preview: bool = False,
) -> bool:
    from autonomair.vision import PrecisionLand, TargetDetector

    camera = open_camera(vehicle)  # before takeoff, so a missing camera never flies
    try:
        with supervised(vehicle, config, simulation=simulation) as flight:
            flight.arm_and_takeoff(min(15, config.max_altitude))
            on_target = PrecisionLand(
                vehicle, TargetDetector(config), camera, config, preview=preview
            ).run()
            flight.wait_until_landed()
            return on_target
    finally:
        camera.close()


def swarm(
    connections: list[str], config: MissionConfig, *, simulation: bool, hold: float = 15
) -> None:
    coordinator = SwarmCoordinator(config, simulation=simulation)
    coordinator.connect_all(connections)
    try:
        try:
            coordinator.takeoff_all()
            for formation in FORMATIONS:
                coordinator.fly_formation(formation, hold)
                for row in coordinator.status():
                    log.info("%s", row)
        finally:
            coordinator.rtl_all()
    finally:
        coordinator.disconnect_all()
