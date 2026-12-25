# AutonomAir

[![CI](https://github.com/MuaazTasawar/autonomair/actions/workflows/ci.yml/badge.svg)](https://github.com/MuaazTasawar/autonomair/actions/workflows/ci.yml)
![Python](https://img.shields.io/badge/Python-3.10%20to%203.13-blue)
![License](https://img.shields.io/badge/License-MIT-green)

Autonomous drone missions on ArduPilot: waypoint flights, vision-guided landing, swarm
formations and a live web dashboard. Everything runs in ArduPilot's SITL simulator, so no
hardware is needed.

> **Flown in simulation only.** AutonomAir has never been tested on a physical aircraft. Read
> [Real vehicles](#real-vehicles) before you connect one.

## Features

- **Missions** that always end on the ground. Any error, Ctrl+C or SIGTERM in flight triggers a
  return to launch.
- **Safety monitor** for battery, geofence, altitude and link. It repeats a failsafe until the
  vehicle confirms it, then lets a pilot take over.
- **Precision landing** using OpenCV and a PID controller, with a simulated camera that closes the
  control loop without a webcam.
- **Swarm** flights in line, triangle, V and circle formations, at staggered altitudes.
- **Dashboard** with live telemetry, map, attitude indicator and guarded commands, behind an
  access token.

## Quick start

You need Python 3.10 or newer and [uv](https://docs.astral.sh/uv/getting-started/installation/).

```bash
git clone https://github.com/MuaazTasawar/autonomair.git
cd autonomair
uv sync
uv run autonomair
```

The last command starts a simulator and opens the mission menu. The simulator binary is downloaded
the first time.

Without uv, run `pip install -e .` in a virtual environment, then `autonomair`.
`python main.py` also still works.

## Commands

| Command | What it does |
|---|---|
| `autonomair` | Interactive menu |
| `autonomair takeoff` | Take off, hover, land |
| `autonomair waypoints` | Fly the configured waypoints and return |
| `autonomair full` | Take off, hover, waypoints, return |
| `autonomair precision-land` | Land on a coloured target |
| `autonomair swarm` | Fly several drones through every formation |
| `autonomair dashboard` | Serve the dashboard on its own |
| `autonomair check-config` | Validate the configuration |

Useful options (`autonomair --help` lists them all):

| Option | Meaning |
|---|---|
| `--dashboard` | Serve the dashboard while a mission flies |
| `--speedup 5` | Run the simulator five times faster |
| `--camera 0` | Use a webcam instead of the simulated camera |
| `--preview` | Show the camera view in a window |
| `--config FILE` | Use another configuration file |
| `--log-file FILE` | Also write logs to a rotating file |

A webcam finds the target but cannot close the loop: its picture does not change when the
*simulated* drone moves, so an off-centre target makes the drone drift slowly.

Exit codes: `0` success, `1` mission failed, `2` bad configuration or options, `130` interrupted.

## Dashboard

```bash
uv run autonomair full --dashboard
```

Open the printed link. It contains a one-time access token.

- Set `AUTONOMAIR_DASHBOARD_TOKEN` (16 characters or more) to use a fixed token. It is required
  when `--host` is anything other than this machine.
- The dashboard speaks plain HTTP. Put it behind a TLS reverse proxy before exposing it to a
  network.
- `GET /api/telemetry` returns one snapshot and needs `Authorization: Bearer <token>`.
  `GET /healthz` is public.
- Disarming is refused in flight. Arming asks for confirmation and needs a vehicle that is ready.

## Docker

```bash
cp .env.example .env    # then set a token in .env
docker compose up --build
```

Then open <http://localhost:5000> and paste the token. To fly a mission instead:

```bash
docker compose run --rm autonomair full --speedup 5
```

## Configuration

Settings live in [`config/mission_params.json`](config/mission_params.json). Another file can be
chosen with `--config` or `AUTONOMAIR_CONFIG`. Unknown keys and unsafe values are rejected at
startup, so a misspelt limit never silently falls back to a default. Distances are metres, speeds
m/s and times seconds.

| Setting | Default | Meaning |
|---|---|---|
| `takeoff_altitude`, `rtl_altitude` | 10, 15 | Climb and return altitudes |
| `waypoints` | 4 points | The mission; must fit inside the geofence |
| `waypoint_acceptance_radius` | 2 | How close counts as reached |
| `geofence_radius`, `max_altitude` | 500, 120 | Crossing either triggers a return |
| `battery_failsafe_percent` | 20 | Return to launch at this level |
| `battery_critical_percent` | 10 | Land immediately at this level |
| `link_timeout` | 5 | Heartbeat silence that counts as a lost link |
| `swarm_size`, `formation_spacing` | 3, 10 | Number of drones and distance between them |
| `formation_altitude_step` | 2 | Vertical gap between drones |
| `target_color_lower`, `target_color_upper` | green | Target colour range in OpenCV HSV |
| `camera_hfov_deg` | 62 | Horizontal field of view of the camera |
| `landing_*`, `target_lost_timeout` | | Landing controller speed, gains and patience |
| `*_timeout` | | How long each flight step may take |

## Safety behaviour

| Situation | Response |
|---|---|
| Not ready, low battery, no home, waypoint outside the fence | Never arms |
| Battery low, or geofence or altitude limit crossed | Return to launch |
| Battery critical | Land immediately |
| Error, Ctrl+C or SIGTERM in flight | Return to launch, wait for landing |
| Landing target lost | Hold, then land in place |
| Pilot or dashboard changes the mode | Mission stops and sends nothing more |
| Link lost | Mission fails; the autopilot's own failsafe must act |

### Real vehicles

`--connect ADDRESS` flies a real vehicle, for example `--connect udp:127.0.0.1:14550`. Repeat it to
fly a swarm. In this mode the autopilot's arming checks and failsafes are left alone; they are
switched off only in the simulator. AutonomAir does set `RTL_ALT` and `WPNAV_RADIUS` from the
configuration. Before trying it:

- Replace the example waypoints. They are near Canberra, Australia.
- Configure ArduPilot's own geofence, battery, RC and ground-station failsafes. This monitor runs on
  your computer and cannot help once the link is gone.
- Precision landing assumes a camera that points straight down and stays level.
- Test with the propellers off, keep a pilot on the RC transmitter, and follow local law.

## Development

```bash
uv run pytest            # unit tests, about half a minute
uv run pytest -m sitl    # real simulator flights, about 7 minutes
uv run ruff check . && uv run ruff format --check . && uv run mypy
```

```
autonomair/
├── cli.py            Command line and menu
├── missions.py       Complete missions and in-flight recovery
├── simulator.py      SITL processes
├── config.py         Typed, validated settings
├── core/             Vehicle commands, takeoff, waypoints, safety monitor
├── vision/           Cameras, target detection, precision landing
├── swarm/            Formation geometry and coordination
└── dashboard/        Flask and Socket.IO server, web page
tests/unit/           Fast tests against a fake vehicle and clock
tests/integration/    Flights in the simulator
```

See [`docs/production-plan.md`](docs/production-plan.md) for the reasoning behind this design, and
[`CHANGELOG.md`](CHANGELOG.md) for what changed.

### Known limitations

- DroneKit is no longer actively developed. AutonomAir patches it for current Python versions at import.
- `dronekit-sitl` provides ArduCopter 3.3, an old release, and downloads it over plain HTTP without
  a checksum. Run it on a trusted network.
- The dashboard page loads Leaflet, Socket.IO and map tiles from the internet.

## License

[MIT](LICENSE)
