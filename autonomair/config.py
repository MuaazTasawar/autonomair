"""Mission configuration: typed, validated, and rejected early when unsafe."""

import dataclasses
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from autonomair.errors import ConfigError

ENV_VAR = "AUTONOMAIR_CONFIG"
DEFAULT_PATH = Path("config") / "mission_params.json"


@dataclass(frozen=True)
class Waypoint:
    lat: float
    lon: float
    alt: float


@dataclass(frozen=True)
class MissionConfig:
    """All tunable parameters. Distances are metres, speeds m/s, times seconds."""

    # Flight
    takeoff_altitude: float = 10
    default_altitude: float = 10
    default_airspeed: float = 5
    waypoint_acceptance_radius: float = 2
    rtl_altitude: float = 15
    waypoints: tuple[Waypoint, ...] = ()

    # Safety limits
    geofence_radius: float = 500
    max_altitude: float = 120
    battery_failsafe_percent: float = 20
    battery_critical_percent: float = 10
    link_timeout: float = 5

    # How long to wait for the vehicle before treating a step as failed
    preflight_timeout: float = 60
    climb_timeout: float = 60
    landing_timeout: float = 180
    waypoint_timeout: float = 120

    # Swarm
    swarm_size: int = 3
    formation_spacing: float = 10
    formation_altitude_step: float = 2

    # Vision
    target_color_lower: tuple[int, int, int] = (25, 40, 40)
    target_color_upper: tuple[int, int, int] = (95, 255, 255)
    camera_hfov_deg: float = 62
    landing_max_speed: float = 1.0
    landing_descent_speed: float = 0.5
    landing_kp: float = 0.5
    landing_ki: float = 0.02
    landing_kd: float = 0.1
    target_lost_timeout: float = 10

    def __post_init__(self) -> None:
        problems = list(self._problems())
        if problems:
            raise ConfigError("Invalid configuration: " + "; ".join(problems))

    def _problems(self) -> "list[str]":
        problems: list[str] = []
        may_be_zero = {
            "battery_failsafe_percent",
            "battery_critical_percent",
            "landing_ki",
            "landing_kd",
        }
        for field in dataclasses.fields(self):
            value = getattr(self, field.name)
            if field.name in ("waypoints", "target_color_lower", "target_color_upper"):
                continue
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                problems.append(f"{field.name} must be a number")
            elif (
                not math.isfinite(value)
                or value < 0
                or (value == 0 and field.name not in may_be_zero)
            ):
                problems.append(f"{field.name} must be positive")
        if not isinstance(self.swarm_size, int):
            problems.append("swarm_size must be a whole number")
        if problems:
            return problems  # the comparisons below need valid numbers

        for name in ("takeoff_altitude", "default_altitude", "rtl_altitude"):
            if getattr(self, name) > self.max_altitude:
                problems.append(f"{name} is above max_altitude ({self.max_altitude} m)")
        if not self.battery_critical_percent <= self.battery_failsafe_percent <= 100:
            problems.append("need battery_critical_percent <= battery_failsafe_percent <= 100")
        if not self.camera_hfov_deg < 180:
            problems.append("camera_hfov_deg must be below 180")

        top = (self.swarm_size - 1) * self.formation_altitude_step
        if max(self.takeoff_altitude, self.rtl_altitude) + top > self.max_altitude:
            problems.append("the highest swarm drone would exceed max_altitude")

        hsv_limits = (179, 255, 255)
        for name in ("target_color_lower", "target_color_upper"):
            color = getattr(self, name)
            if len(color) != 3 or not all(
                isinstance(c, int) and 0 <= c <= limit
                for c, limit in zip(color, hsv_limits, strict=False)
            ):
                problems.append(f"{name} must be an OpenCV HSV triple (H 0-179, S and V 0-255)")

        for number, wp in enumerate(self.waypoints, start=1):
            if not (-90 <= wp.lat <= 90 and -180 <= wp.lon <= 180):
                problems.append(f"waypoint {number} has invalid coordinates")
            if not 0 < wp.alt <= self.max_altitude:
                problems.append(f"waypoint {number} altitude must be in (0, {self.max_altitude}] m")
        return problems


def from_dict(data: dict[str, Any]) -> MissionConfig:
    known = {field.name for field in dataclasses.fields(MissionConfig)}
    unknown = sorted(set(data) - known)
    if unknown:
        # A misspelt safety limit must not silently fall back to its default.
        raise ConfigError(f"Unknown configuration keys: {', '.join(unknown)}")
    values = dict(data)
    try:
        if "waypoints" in values:
            values["waypoints"] = tuple(
                Waypoint(float(wp["lat"]), float(wp["lon"]), float(wp["alt"]))
                for wp in values["waypoints"]
            )
        for name in ("target_color_lower", "target_color_upper"):
            if name in values:
                values[name] = tuple(values[name])
    except (KeyError, TypeError, ValueError) as exc:
        raise ConfigError(f"Malformed configuration value: {exc!r}") from exc
    return MissionConfig(**values)


def load(path: Path | None = None) -> MissionConfig:
    """Load from ``path``, else ``$AUTONOMAIR_CONFIG``, else ``config/mission_params.json``.

    Built-in defaults apply only when no path was given and the default file is absent.
    """
    if path is None and os.environ.get(ENV_VAR):
        path = Path(os.environ[ENV_VAR])
    if path is None:
        if not DEFAULT_PATH.exists():
            return MissionConfig()
        path = DEFAULT_PATH
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except OSError as exc:
        raise ConfigError(f"Cannot read {path}: {exc}") from exc
    except ValueError as exc:
        raise ConfigError(f"{path} is not valid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise ConfigError(f"{path} must contain a JSON object")
    return from_dict(data)
