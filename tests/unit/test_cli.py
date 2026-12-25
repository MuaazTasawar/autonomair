import json
import signal
import socket
from contextlib import contextmanager

import pytest

from autonomair import cli, missions, simulator
from autonomair.errors import FlightError, PreflightError


@pytest.fixture(autouse=True)
def isolate(monkeypatch, tmp_path):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(cli.log, "configure", lambda *args: None)
    previous = signal.getsignal(signal.SIGTERM)
    yield
    signal.signal(signal.SIGTERM, previous)


@pytest.fixture
def connected(monkeypatch, vehicle):
    """Replaces the simulator and connection, recording how they were used."""
    used = []

    @contextmanager
    def sitl(instance=0, speedup=1):
        used.append(f"sitl-{instance}")
        yield f"sitl-{instance}"

    def connect(address):
        used.append(address)
        return vehicle

    monkeypatch.setattr(simulator, "sitl", sitl)
    monkeypatch.setattr(cli, "connect_vehicle", connect)
    return used


def test_check_config(capsys):
    assert cli.main(["check-config"]) == 0
    assert "valid" in capsys.readouterr().out


def test_bad_config_exits_2(tmp_path):
    path = tmp_path / "bad.json"
    path.write_text(json.dumps({"geofence_radius": -1}))
    assert cli.main(["check-config", "--config", str(path)]) == 2


@pytest.mark.parametrize(
    "argv",
    [
        ["takeoff", "--camera", "front"],
        ["takeoff", "--speedup", "0"],
        ["takeoff", "--connect", "a", "--connect", "b"],
        ["precision-land", "--connect", "a", "--camera", "sim"],
        ["swarm", "--dashboard"],
    ],
)
def test_contradictory_options_exit_2(argv, connected):
    assert cli.main(argv) == 2
    assert connected == []


@pytest.mark.parametrize(
    ("argv", "simulation"), [([], True), (["--connect", "udp:127.0.0.1:14550"], False)]
)
def test_only_the_simulator_counts_as_simulation(argv, simulation, connected, monkeypatch, vehicle):
    seen = {}
    monkeypatch.setattr(
        missions, "takeoff_and_land", lambda v, c, simulation: seen.update(simulation=simulation)
    )
    assert cli.main(["takeoff", *argv]) == 0
    assert seen == {"simulation": simulation}
    assert vehicle.closed


@pytest.mark.parametrize(("error", "code"), [(FlightError("x"), 1), (KeyboardInterrupt(), 130)])
def test_failure_exit_codes(error, code, connected, monkeypatch, vehicle):
    def fail(*args, **kwargs):
        raise error

    monkeypatch.setattr(missions, "takeoff_and_land", fail)
    assert cli.main(["takeoff"]) == code
    assert vehicle.closed


def test_menu_survives_a_failed_mission(connected, monkeypatch, capsys):
    def fail(*args, **kwargs):
        raise FlightError("x")

    monkeypatch.setattr(missions, "takeoff_and_land", fail)
    answers = iter(["1", "nonsense", "0"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
    assert cli.main([]) == 0
    assert "Invalid option" in capsys.readouterr().out


def test_swarm_leaves_instance_zero_free(connected, monkeypatch):
    flown = []
    monkeypatch.setattr(missions, "swarm", lambda addresses, c, simulation: flown.extend(addresses))
    assert cli.main(["swarm"]) == 0
    assert flown == ["sitl-1", "sitl-2", "sitl-3"]


def test_simulator_refuses_a_busy_port(monkeypatch):
    with socket.socket() as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen()
        monkeypatch.setattr(simulator, "BASE_PORT", busy.getsockname()[1])
        with pytest.raises(PreflightError, match="in use"):
            with simulator.sitl():
                pass


def test_dashboard_is_loaded_before_the_vehicle_connects(connected, monkeypatch, vehicle):
    import sys

    loaded = []
    monkeypatch.setattr(missions, "takeoff_and_land", lambda *args, **kwargs: None)
    monkeypatch.setattr(cli, "_dashboard_server", lambda args, vehicle: lambda: None)
    monkeypatch.delitem(sys.modules, "autonomair.dashboard.app", raising=False)

    def connect(address):
        loaded.append("autonomair.dashboard.app" in sys.modules)
        return vehicle

    monkeypatch.setattr(cli, "connect_vehicle", connect)
    assert cli.main(["takeoff", "--dashboard"]) == 0
    assert loaded == [True]


def test_dashboard_crash_does_not_end_the_mission(caplog):
    def serve():
        raise OSError("port in use")

    cli._in_background(serve)
    assert "mission continues" in caplog.text
