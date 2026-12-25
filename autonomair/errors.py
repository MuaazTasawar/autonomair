"""Exceptions raised by AutonomAir. Catch ``AutonomairError`` to catch them all."""


class AutonomairError(Exception):
    """Base class for every expected failure."""


class ConfigError(AutonomairError):
    """The configuration is missing, malformed or unsafe."""


class PreflightError(AutonomairError):
    """The vehicle is not ready to fly. Raised before the motors start."""


class FlightError(AutonomairError):
    """A command was not carried out by the vehicle in time."""


class LinkLostError(FlightError):
    """No heartbeat from the vehicle."""


class MissionAborted(AutonomairError):
    """Something else (a failsafe, the dashboard, a pilot) changed the flight mode.

    Whoever changed it is in control, so callers must not send further commands.
    """
