"""Reads vehicle state and broadcasts it to connected dashboards."""

import logging
import math
import time
from typing import Any

from flask_socketio import SocketIO

log = logging.getLogger(__name__)


def _number(value: Any, digits: int, scale: float = 1.0) -> float | None:
    """Round a reading; anything unknown becomes None rather than a believable zero."""
    if value is None or not math.isfinite(value):
        return None
    return round(value * scale, digits)


def snapshot(vehicle: Any) -> dict[str, Any]:
    location = vehicle.location.global_relative_frame
    attitude, battery, gps = vehicle.attitude, vehicle.battery, vehicle.gps_0
    velocity = vehicle.velocity or [None, None, None]
    degrees = 180 / math.pi
    return {
        "lat": _number(location.lat, 7),
        "lon": _number(location.lon, 7),
        "alt": _number(location.alt, 2),
        "roll": _number(attitude.roll, 2, degrees),
        "pitch": _number(attitude.pitch, 2, degrees),
        "yaw": _number(attitude.yaw, 2, degrees),
        "vx": _number(velocity[0], 2),
        "vy": _number(velocity[1], 2),
        "vz": _number(velocity[2], 2),
        "groundspeed": _number(vehicle.groundspeed, 2),
        "airspeed": _number(vehicle.airspeed, 2),
        "battery_level": battery.level if battery and (battery.level or 0) >= 0 else None,
        "battery_voltage": _number(battery.voltage, 2) if battery else None,
        "mode": vehicle.mode.name,
        "armed": bool(vehicle.armed),
        "heading": vehicle.heading,
        "ekf_ok": bool(vehicle.ekf_ok),
        "is_armable": bool(vehicle.is_armable),
        "gps_fix": gps.fix_type if gps else None,
        "satellites": gps.satellites_visible if gps else None,
        "heartbeat_age": _number(vehicle.last_heartbeat, 1),
        "timestamp": round(time.time(), 3),
    }


class TelemetryStream:
    """Emits a ``telemetry`` event at a fixed interval.

    It runs as a Socket.IO background task because emitting from an ordinary thread is
    not safe when the server runs on gevent.
    """

    def __init__(self, vehicle: Any, socketio: SocketIO, interval: float = 0.5) -> None:
        self.vehicle = vehicle
        self.socketio = socketio
        self.interval = interval
        self.running = False

    def start(self) -> None:
        if not self.running:
            self.running = True
            self.socketio.start_background_task(self._run)

    def stop(self) -> None:
        self.running = False

    def _run(self) -> None:
        while self.running:
            try:
                self.socketio.emit("telemetry", snapshot(self.vehicle))
            except Exception:
                log.exception("Could not broadcast telemetry")
            self.socketio.sleep(self.interval)
