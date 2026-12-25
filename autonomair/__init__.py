"""AutonomAir: autonomous drone missions on ArduPilot."""

from importlib.metadata import PackageNotFoundError, version

from autonomair import _compat

_compat.apply()

try:
    __version__ = version("autonomair")
except PackageNotFoundError:  # running from a source tree that was never installed
    __version__ = "0.0.0+source"

__all__ = ["__version__"]
