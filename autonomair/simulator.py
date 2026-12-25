"""Starts and stops ArduPilot SITL processes."""

import logging
import socket
from collections.abc import Iterator
from contextlib import contextmanager

from autonomair.errors import PreflightError

log = logging.getLogger(__name__)

COPTER_VERSION = "3.3"
BASE_PORT = 5760


@contextmanager
def sitl(instance: int = 0, speedup: int = 1) -> Iterator[str]:
    """Run one simulated copter and yield its connection string."""
    from dronekit_sitl import SITL

    # Otherwise we would silently connect to, and fly, somebody else's simulator.
    port = BASE_PORT + 10 * instance
    with socket.socket() as probe:
        probe.settimeout(1)
        if probe.connect_ex(("127.0.0.1", port)) == 0:
            raise PreflightError(f"Port {port} is in use; is another simulator running?")

    log.info("Starting simulator %d", instance)
    process = SITL(instance=instance)
    process.download("copter", COPTER_VERSION)
    process.launch([], await_ready=True, speedup=speedup)
    try:
        if process.poll() is not None:
            raise PreflightError("The simulator exited during startup")
        yield process.connection_string()
    finally:
        process.stop()
        log.info("Stopped simulator %d", instance)
