import json
import re

import pytest

from autonomair.dashboard.app import create_app, resolve_token, run_command
from autonomair.dashboard.telemetry_stream import snapshot
from autonomair.errors import ConfigError

TOKEN = "a-test-token-that-is-long"


@pytest.fixture
def dashboard(vehicle, monkeypatch):
    dash = create_app(vehicle, TOKEN)
    monkeypatch.setattr(dash.stream, "start", lambda: None)
    return dash


def connect(dashboard, auth):
    return dashboard.socketio.test_client(dashboard.app, auth=auth)


@pytest.mark.parametrize(
    "auth", [None, {}, {"token": "wrong"}, {"token": None}, {"token": "é"}, "text", [1]]
)
def test_socket_rejects_bad_credentials(dashboard, auth):
    assert not connect(dashboard, auth).is_connected()


def test_command_round_trip(dashboard, vehicle):
    client = connect(dashboard, {"token": TOKEN})
    assert client.is_connected()
    assert client.emit("command", {"action": "rtl"}, callback=True)["ok"]
    assert vehicle.modes_sent == ["RTL"]


@pytest.mark.parametrize("data", [None, "rtl", {}, {"action": "explode"}, {"action": ["rtl"]}])
def test_malformed_commands_do_nothing(dashboard, vehicle, data):
    client = connect(dashboard, {"token": TOKEN})
    assert client.emit("command", data, callback=True)["ok"] is False
    assert vehicle.modes_sent == []


def test_disarm_is_refused_in_flight(airborne):
    ok, message = run_command(airborne, "disarm")
    assert not ok
    assert "LAND" in message
    assert airborne.armed


def test_disarm_is_refused_when_altitude_is_unknown(airborne):
    airborne.alt = None
    assert not run_command(airborne, "disarm")[0]
    assert airborne.armed


def test_arm_and_disarm_on_the_ground(vehicle):
    vehicle.is_armable = False
    assert not run_command(vehicle, "arm")[0]
    vehicle.is_armable = True
    assert run_command(vehicle, "arm")[0]
    assert vehicle.armed
    assert run_command(vehicle, "disarm")[0]
    assert not vehicle.armed


@pytest.mark.parametrize(
    ("header", "status"),
    [(None, 401), ("Bearer wrong", 401), (f"Basic {TOKEN}", 401), (f"Bearer {TOKEN}", 200)],
)
def test_telemetry_api_needs_the_token(dashboard, header, status):
    headers = {"Authorization": header} if header else {}
    response = dashboard.app.test_client().get("/api/telemetry", headers=headers)
    assert response.status_code == status


def test_public_routes(dashboard):
    client = dashboard.app.test_client()
    assert client.get("/healthz").json == {"status": "ok"}
    page = client.get("/")
    assert page.status_code == 200
    assert "unsafe-inline" not in page.headers["Content-Security-Policy"]
    assert TOKEN not in page.text


def test_page_works_under_its_content_policy(dashboard):
    client = dashboard.app.test_client()
    html = client.get("/").text
    assert not re.search(r"\son\w+=|\sstyle=|<style|<script>", html)
    for tag in re.findall(r"<(?:script|link)[^>]*cdnjs[^>]*>", html):
        assert "integrity=" in tag
    for path in re.findall(r'"(/static/[^"]+)"', html):
        assert client.get(path).status_code == 200


def test_unknown_readings_are_null_not_zero(vehicle):
    vehicle.lat = vehicle.alt = vehicle.groundspeed = None
    vehicle.airspeed = float("nan")
    vehicle.battery.level = -1
    vehicle.velocity = None
    data = snapshot(vehicle)
    for key in ("lat", "alt", "groundspeed", "airspeed", "battery_level", "vx"):
        assert data[key] is None
    json.dumps(data, allow_nan=False)


def test_token_rules():
    assert resolve_token("0.0.0.0", "configured") == "configured"  # noqa: S104
    assert resolve_token("127.0.0.1", None) != resolve_token("localhost", None)
    for host in ("0.0.0.0", "192.168.1.5", "example.com"):  # noqa: S104
        with pytest.raises(ConfigError, match="AUTONOMAIR_DASHBOARD_TOKEN"):
            resolve_token(host, None)


def test_short_tokens_are_rejected(vehicle):
    with pytest.raises(ConfigError, match="at least"):
        create_app(vehicle, "short")
