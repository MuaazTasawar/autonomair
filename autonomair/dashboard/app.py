"""Web dashboard: live telemetry and a small set of guarded commands.

Everything except the static page and ``/healthz`` needs the access token, because
anyone who can reach the command channel can move the aircraft.
"""

import hmac
import ipaddress
import logging
import secrets
from dataclasses import dataclass
from typing import Any

from flask import Flask, Response, jsonify, render_template, request
from flask_socketio import ConnectionRefusedError, SocketIO

from autonomair.core.vehicle import send_mode
from autonomair.dashboard.telemetry_stream import TelemetryStream, snapshot
from autonomair.errors import ConfigError

log = logging.getLogger(__name__)

TOKEN_ENV_VAR = "AUTONOMAIR_DASHBOARD_TOKEN"  # noqa: S105 - the variable's name, not a secret
MIN_TOKEN_LENGTH = 16

CONTENT_SECURITY_POLICY = "; ".join(
    [
        "default-src 'self'",
        "script-src 'self' https://cdnjs.cloudflare.com",
        "style-src 'self' https://cdnjs.cloudflare.com",
        "img-src 'self' data: https://*.tile.openstreetmap.org https://cdnjs.cloudflare.com",
        "connect-src 'self'",
        "object-src 'none'",
        "base-uri 'none'",
        "frame-ancestors 'none'",
    ]
)


@dataclass
class Dashboard:
    app: Flask
    socketio: SocketIO
    stream: TelemetryStream
    token: str


def run_command(vehicle: Any, action: Any) -> tuple[bool, str]:
    """Carry out one dashboard command. Returns success and a message for the operator."""
    if action in ("rtl", "land"):
        send_mode(vehicle, action.upper())
        return True, f"{action.upper()} requested"
    if action == "arm":
        if not vehicle.is_armable:
            return False, "Refused: vehicle is not ready to arm"
        vehicle.armed = True
        return True, "ARM requested"
    if action == "disarm":
        alt = vehicle.location.global_relative_frame.alt
        if vehicle.armed and (alt is None or alt > 0.5):
            return False, "Refused: disarming in flight would drop the vehicle. Use LAND."
        vehicle.armed = False
        return True, "DISARM requested"
    return False, "Unknown command"


def create_app(vehicle: Any, token: str) -> Dashboard:
    if len(token) < MIN_TOKEN_LENGTH:
        raise ConfigError(f"The dashboard token needs at least {MIN_TOKEN_LENGTH} characters")

    app = Flask(__name__)
    app.config["SECRET_KEY"] = secrets.token_hex(32)
    # Without cors_allowed_origins, Socket.IO accepts same-origin pages only.
    socketio = SocketIO(app, async_mode="gevent", max_http_buffer_size=10_000)
    stream = TelemetryStream(vehicle, socketio)

    def authorized(candidate: Any) -> bool:
        return isinstance(candidate, str) and hmac.compare_digest(
            candidate.encode(), token.encode()
        )

    @app.after_request
    def security_headers(response: Response) -> Response:
        response.headers["Content-Security-Policy"] = CONTENT_SECURITY_POLICY
        response.headers["X-Content-Type-Options"] = "nosniff"
        # OpenStreetMap's tile policy needs a referrer, so send the origin and no more.
        response.headers["Referrer-Policy"] = "strict-origin-when-cross-origin"
        return response

    @app.get("/")
    def index() -> str:
        return render_template("index.html")

    @app.get("/healthz")
    def healthz() -> Response:
        return jsonify(status="ok")

    @app.get("/api/telemetry")
    def telemetry() -> Response | tuple[Response, int]:
        scheme, _, candidate = request.headers.get("Authorization", "").partition(" ")
        if scheme.lower() != "bearer" or not authorized(candidate):
            return jsonify(error="unauthorized"), 401
        return jsonify(snapshot(vehicle))

    @socketio.on("connect")
    def on_connect(auth: Any = None) -> None:
        if not authorized(auth.get("token") if isinstance(auth, dict) else None):
            log.warning("Rejected a dashboard connection from %s", request.remote_addr)
            raise ConnectionRefusedError("unauthorized")
        log.info("Dashboard client connected from %s", request.remote_addr)
        stream.start()

    @socketio.on("command")
    def on_command(data: Any) -> dict[str, Any]:
        action = data.get("action") if isinstance(data, dict) else None
        try:
            ok, message = run_command(vehicle, action)
        except Exception:
            log.exception("Dashboard command failed")
            ok, message = False, "Command failed; see the server log"
        log.warning("Dashboard command %r from %s: %s", action, request.remote_addr, message)
        return {"ok": ok, "message": message}

    return Dashboard(app, socketio, stream, token)


def resolve_token(host: str, configured: str | None) -> str:
    """Use the configured token, or make a one-off one when only this machine can connect."""
    if configured:
        return configured
    try:
        local = host == "localhost" or ipaddress.ip_address(host).is_loopback
    except ValueError:
        local = False
    if not local:
        raise ConfigError(f"Set {TOKEN_ENV_VAR} before exposing the dashboard on {host}")
    return secrets.token_urlsafe(24)
