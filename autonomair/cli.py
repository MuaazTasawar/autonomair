"""Command line interface."""

import argparse
import logging
import os
import signal
import sys
import threading
from collections.abc import Callable, Iterator, Sequence
from contextlib import ExitStack, contextmanager
from pathlib import Path
from typing import Any

from autonomair import __version__, config, log, missions, simulator
from autonomair.config import MissionConfig
from autonomair.core.vehicle import connect_vehicle, load_home
from autonomair.errors import AutonomairError, ConfigError
from autonomair.vision.cameras import Camera, OpenCVCamera, SimulatedCamera

logger = logging.getLogger(__name__)

COMMANDS = {
    "menu": "choose missions interactively (default)",
    "takeoff": "take off, hover and land",
    "waypoints": "fly the configured waypoints and return",
    "precision-land": "land on a coloured target using a camera",
    "swarm": "fly several drones through every formation",
    "dashboard": "serve the live dashboard only",
    "full": "take off, hover, fly the waypoints and return",
    "check-config": "validate the configuration and exit",
}

MENU = """
AutonomAir mission menu
  1. Takeoff, hover and land
  2. Waypoint mission
  3. Precision landing (vision)
  4. Swarm formation flight
  5. Live telemetry dashboard
  6. Full mission sequence
  0. Exit
"""
MENU_CHOICES = {
    "1": "takeoff",
    "2": "waypoints",
    "3": "precision-land",
    "4": "swarm",
    "5": "dashboard",
    "6": "full",
}


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog="autonomair",
        description="Autonomous drone missions. Runs a simulator unless --connect is given.",
        epilog="commands:\n" + "\n".join(f"  {k:15} {v}" for k, v in COMMANDS.items()),
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    parser.add_argument("command", nargs="?", default="menu", choices=COMMANDS, metavar="command")
    parser.add_argument("--version", action="version", version=__version__)
    parser.add_argument("--config", type=Path, help=f"configuration file (or ${config.ENV_VAR})")
    parser.add_argument(
        "--connect",
        action="append",
        metavar="ADDRESS",
        help="fly a REAL vehicle at this MAVLink address; repeat it for a swarm",
    )
    parser.add_argument("--speedup", type=int, default=1, help="simulator speed multiplier")
    parser.add_argument(
        "--camera", help="camera number, or 'sim' for a rendered target (default in simulation)"
    )
    parser.add_argument("--preview", action="store_true", help="show the camera view in a window")
    parser.add_argument(
        "--dashboard", action="store_true", help="also serve the dashboard during the mission"
    )
    parser.add_argument("--host", default="127.0.0.1", help="dashboard address")
    parser.add_argument("--port", type=int, default=5000, help="dashboard port")
    parser.add_argument(
        "--log-level", default="info", choices=["debug", "info", "warning", "error"]
    )
    parser.add_argument("--log-file", type=Path, help="also write logs to this rotating file")
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    log.configure(args.log_level, args.log_file)
    # Let `docker stop` and service managers trigger the same recovery as Ctrl+C.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    try:
        settings = config.load(args.config)
        if args.command == "check-config":
            print("Configuration is valid.")
            return 0
        _validate(args)
        if args.command == "swarm":
            _swarm(args, settings)
        else:
            if args.dashboard or args.command in ("dashboard", "menu"):
                # Loading the web stack can take seconds, long enough to starve the vehicle
                # link into a timeout, so it must never happen while something is flying.

                import autonomair.dashboard.app  # noqa: F401
            with _vehicle(args) as vehicle:
                _with_vehicle(args, settings, vehicle)
    except ConfigError as exc:
        logger.error("%s", exc)
        return 2
    except AutonomairError as exc:
        logger.error("%s: %s", type(exc).__name__, exc)
        return 1
    except KeyboardInterrupt:
        logger.warning("Interrupted")
        return 130
    return 0


def _validate(args: argparse.Namespace) -> None:
    if args.speedup < 1:
        raise ConfigError("--speedup must be at least 1")
    if args.camera not in (None, "sim") and not args.camera.isdecimal():
        raise ConfigError("--camera must be a number or 'sim'")
    if args.connect and args.camera == "sim":
        raise ConfigError("--camera sim cannot guide a real vehicle")
    if args.connect and len(args.connect) > 1 and args.command != "swarm":
        raise ConfigError("Only the swarm command accepts more than one --connect")
    if args.command == "swarm" and args.dashboard:
        raise ConfigError("The dashboard shows a single vehicle and cannot be used with swarm")


@contextmanager
def _vehicle(args: argparse.Namespace) -> Iterator[Any]:
    with ExitStack() as stack:
        if args.connect:
            address = args.connect[0]
        else:
            address = stack.enter_context(simulator.sitl(speedup=args.speedup))
        vehicle = connect_vehicle(address)
        stack.callback(vehicle.close)
        yield vehicle


def _with_vehicle(args: argparse.Namespace, settings: MissionConfig, vehicle: Any) -> None:
    if args.command == "dashboard":
        _dashboard_server(args, vehicle)()
        return
    if args.dashboard:
        serve = _dashboard_server(args, vehicle)
        threading.Thread(
            target=_in_background, args=(serve,), name="dashboard", daemon=True
        ).start()
    if args.command == "menu":
        _menu(args, settings, vehicle)
    else:
        _fly(args.command, args, settings, vehicle)


def _menu(args: argparse.Namespace, settings: MissionConfig, vehicle: Any) -> None:
    while True:
        print(MENU)
        try:
            choice = input("Select option: ").strip()
        except EOFError:
            return
        if choice == "0":
            return
        command = MENU_CHOICES.get(choice)
        try:
            if command is None:
                print("Invalid option.")
            elif command == "swarm":
                _swarm(args, settings)
            elif command == "dashboard":
                _dashboard_server(args, vehicle)()
            else:
                _fly(command, args, settings, vehicle)
        except AutonomairError as exc:
            logger.error("%s: %s", type(exc).__name__, exc)


def _fly(command: str, args: argparse.Namespace, settings: MissionConfig, vehicle: Any) -> None:
    simulation = not args.connect
    if command == "takeoff":
        missions.takeoff_and_land(vehicle, settings, simulation=simulation)
    elif command == "waypoints":
        missions.waypoints(vehicle, settings, simulation=simulation)
    elif command == "full":
        missions.waypoints(vehicle, settings, simulation=simulation, hover=3)
    elif command == "precision-land":
        missions.precision_landing(
            vehicle,
            settings,
            lambda v: _camera(args, settings, v),
            simulation=simulation,
            preview=args.preview,
        )
    print(f"Mission '{command}' complete.")


def _camera(args: argparse.Namespace, settings: MissionConfig, vehicle: Any) -> Camera:
    source = args.camera or ("0" if args.connect else "sim")
    if source != "sim":
        return OpenCVCamera(int(source))
    load_home(vehicle, settings.preflight_timeout)
    home = vehicle.home_location
    # A pad slightly away from home, so there is something to correct.
    pad = (home.lat + 0.00003, home.lon + 0.00002)
    return SimulatedCamera(vehicle, pad, settings.camera_hfov_deg)


def _swarm(args: argparse.Namespace, settings: MissionConfig) -> None:
    if args.connect:
        missions.swarm(args.connect, settings, simulation=False)
    else:
        with ExitStack() as stack:
            # Instance 0 may already be flying from the menu.
            addresses = [
                stack.enter_context(simulator.sitl(instance, args.speedup))
                for instance in range(1, settings.swarm_size + 1)
            ]
            missions.swarm(addresses, settings, simulation=True)
    print("Mission 'swarm' complete.")


def _dashboard_server(args: argparse.Namespace, vehicle: Any) -> Callable[[], None]:
    """Prepare the dashboard and return the function that serves it."""
    from autonomair.dashboard.app import TOKEN_ENV_VAR, create_app, resolve_token

    configured = os.environ.get(TOKEN_ENV_VAR)
    dashboard = create_app(vehicle, resolve_token(args.host, configured))

    def serve() -> None:
        # Only a generated token is printed; a configured one stays out of logs.
        fragment = "" if configured else f"#token={dashboard.token}"
        print(f"Dashboard: http://{args.host}:{args.port}/{fragment}", flush=True)
        dashboard.socketio.run(dashboard.app, host=args.host, port=args.port)

    return serve


def _in_background(serve: Callable[[], None]) -> None:
    try:
        serve()
    except Exception:
        logger.exception("The dashboard stopped; the mission continues without it")


if __name__ == "__main__":
    sys.exit(main())
