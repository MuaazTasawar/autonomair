import json
import logging
from pathlib import Path

import pytest

from autonomair import config as config_module
from autonomair import geo, log
from autonomair.config import MissionConfig
from autonomair.errors import ConfigError

REPO_CONFIG = Path(__file__).parents[2] / "config" / "mission_params.json"


def test_dronekit_imports_without_a_manual_patch():
    import dronekit

    assert dronekit.connect


def test_shipped_config_is_valid_and_has_waypoints():
    assert len(config_module.load(REPO_CONFIG).waypoints) == 4


@pytest.mark.parametrize(
    ("override", "message"),
    [
        ({"geofence_radius": 0}, "geofence_radius"),
        ({"geofence_radius": "500"}, "geofence_radius"),
        ({"geofence_radius": float("nan")}, "geofence_radius"),
        ({"geofence_radius": True}, "geofence_radius"),
        ({"takeoff_altitude": 200}, "max_altitude"),
        ({"battery_critical_percent": 50}, "battery_critical_percent"),
        ({"swarm_size": 2.5}, "swarm_size"),
        ({"swarm_size": 100}, "swarm drone"),
        ({"target_color_upper": [200, 255, 255]}, "target_color_upper"),
        ({"target_color_upper": [90, 255]}, "target_color_upper"),
        ({"waypoints": [{"lat": 0, "lon": 0}]}, "Malformed"),
        ({"waypoints": [{"lat": 0, "lon": 0, "alt": 0}]}, "waypoint 1"),
        ({"waypoints": [{"lat": 91, "lon": 0, "alt": 5}]}, "waypoint 1"),
        ({"geofence_raduis": 100}, "Unknown configuration keys: geofence_raduis"),
    ],
)
def test_unsafe_config_is_rejected(override, message):
    with pytest.raises(ConfigError, match=message):
        config_module.from_dict(override)


def test_load_order(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.delenv(config_module.ENV_VAR, raising=False)
    assert config_module.load() == MissionConfig()

    from_env = tmp_path / "env.json"
    from_env.write_text(json.dumps({"takeoff_altitude": 7}))
    monkeypatch.setenv(config_module.ENV_VAR, str(from_env))
    assert config_module.load().takeoff_altitude == 7

    explicit = tmp_path / "explicit.json"
    explicit.write_text(json.dumps({"takeoff_altitude": 8}))
    assert config_module.load(explicit).takeoff_altitude == 8


@pytest.mark.parametrize("content", ["{not json", "[]"])
def test_malformed_file_is_a_config_error(tmp_path, content):
    path = tmp_path / "bad.json"
    path.write_text(content)
    with pytest.raises(ConfigError):
        config_module.load(path)


def test_named_file_that_is_missing_is_an_error(tmp_path):
    with pytest.raises(ConfigError, match="Cannot read"):
        config_module.load(tmp_path / "missing.json")


def test_distance():
    assert geo.distance_m(10, 20, 10, 20) == 0
    assert geo.distance_m(0, 0, 1, 0) == pytest.approx(111_195, abs=1)


def test_offset_round_trips():
    lat, lon = geo.offset(-35.0, 149.0, 30, -40)
    assert geo.north_east_m(-35.0, 149.0, lat, lon) == pytest.approx((30, -40), abs=0.01)
    assert geo.distance_m(-35.0, 149.0, lat, lon) == pytest.approx(50, abs=0.05)


def test_rotate_heading_east():
    assert geo.rotate(1, 0, 90) == pytest.approx((0, 1))  # forward is east
    assert geo.rotate(0, 1, 90) == pytest.approx((-1, 0))  # right is south


def test_log_file_is_written(tmp_path):
    path = tmp_path / "logs" / "flight.log"
    root = logging.getLogger()
    before, level = root.handlers[:], root.level
    try:
        log.configure("info", path)
        logging.getLogger("autonomair.test").info("hello")
        assert "hello" in path.read_text(encoding="utf-8")
    finally:
        for handler in root.handlers[:]:
            root.removeHandler(handler)
            handler.close()
        for handler in before:
            root.addHandler(handler)
        root.setLevel(level)
