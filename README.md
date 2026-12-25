<div align="center">

# ✦ AutonomAir

**Autonomous drone missions with failsafes you can test: waypoint flights, vision-guided landing,
swarm formations and a live dashboard, on ArduPilot.**

[![CI](https://github.com/MuaazTasawar/autonomair/actions/workflows/ci.yml/badge.svg)](https://github.com/MuaazTasawar/autonomair/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/License-MIT-yellow.svg)](LICENSE)
![Python](https://img.shields.io/badge/Python-3.10%20to%203.13-3776AB?logo=python&logoColor=white)
![ArduPilot](https://img.shields.io/badge/ArduPilot-SITL-FFC107)
![MAVLink](https://img.shields.io/badge/protocol-MAVLink-1f6feb)
![OpenCV](https://img.shields.io/badge/vision-OpenCV-5C3EE8?logo=opencv&logoColor=white)
![Flask](https://img.shields.io/badge/dashboard-Flask%20%2B%20Socket.IO-000000?logo=flask&logoColor=white)
![Docker](https://img.shields.io/badge/Docker-ready-2496ED?logo=docker&logoColor=white)

No hardware needed. Every flight runs in ArduPilot's own simulator.

[Quick start](#quick-start) · [Screenshots](#screenshots) · [Architecture](#architecture) · [Safety](#safety-model) · [Dashboard](#dashboard) · [Configuration](#configuration) · [Limitations](#known-limitations)

<img src="docs/images/dashboard-flight.png" alt="The dashboard during a waypoint mission, showing flight data, attitude, battery, map and event log" width="900">

</div>

---

## Table of contents

1. [Overview](#overview)
2. [Highlights](#highlights)
3. [Screenshots](#screenshots)
4. [Quick start](#quick-start)
5. [Commands](#commands)
6. [Architecture](#architecture)
7. [Safety model](#safety-model)
8. [Precision landing](#precision-landing)
9. [Swarm](#swarm)
10. [Dashboard](#dashboard)
11. [Configuration](#configuration)
12. [Docker](#docker)
13. [Testing and quality](#testing-and-quality)
14. [Repository layout](#repository-layout)
15. [Troubleshooting](#troubleshooting)
16. [Known limitations](#known-limitations)
17. [Roadmap](#roadmap)
18. [License](#license)

---

## Overview

AutonomAir plans and flies drone missions from a Python program that talks MAVLink to an ArduPilot
autopilot. It can fly a list of waypoints, land on a coloured pad it finds with a camera, or
coordinate several drones in formation, while a browser dashboard shows what is happening.

Most of the work went into what happens when things go wrong. A drone that loses its mission
program is still in the air, so every mission here is built to end on the ground.

> [!WARNING]
> **Flown in simulation only.** AutonomAir has never been tested on a physical aircraft. Read
> [Real vehicles](#real-vehicles) before you connect one.

## Highlights

- **Every mission ends on the ground.** An error, Ctrl+C or SIGTERM in flight triggers a return to
  launch, and the program waits for the landing before it exits.
- **Failsafes that are confirmed, not just sent.** The safety monitor repeats a command until the
  vehicle reports the new mode, then steps back so that a pilot can take over.
- **No false success.** A stalled or interrupted mission is reported as a failure, with an exit
  code that scripts can check.
- **Closed-loop vision without a webcam.** A simulated camera renders the pad from the drone's real
  position, so the landing controller is tested against its own movements.
- **Safe swarms.** Drones fly at staggered altitudes, so their paths can cross between formations.
- **A dashboard you can expose with care.** Token access, same-origin checks, a strict content
  policy, and a refusal to disarm in flight.
- **Bad settings never fly.** Unknown keys, unsafe limits and waypoints outside the geofence are
  rejected before the motors start.
- **Tested in real simulator flights.** CI breaches the geofence, trips the battery failsafe
  and measures how close each landing comes to the pad.

---

## Screenshots

All pictures come from real simulator flights of this code.

### Dashboard

| Returning to launch after the last waypoint | Locked until the access token is entered |
| --- | --- |
| ![Dashboard in RTL mode, with the flown path on the map](docs/images/dashboard-rtl.png) | ![Dashboard asking for an access token, with commands disabled](docs/images/dashboard-login.png) |

In the picture at the top of this page, the event log shows a disarm command being refused because
the drone was flying.

<details>
<summary><b>On a phone</b></summary>
<br>
<img src="docs/images/dashboard-mobile.png" alt="Dashboard in a single column on a phone-sized screen" width="300">
</details>

### Precision landing

What the simulated camera sees on the way down. The blue cross is the centre of the image, and the
red cross is the detected pad. This flight touched down 10 cm from the centre of the pad.

![Three camera frames: the pad off to one side at 14.6 m, then centred at 8.0 m and 2.9 m](docs/images/precision-landing.png)

### Swarm formations

![Positions of five drones in line, triangle, V and circle formations](docs/images/swarm-formations.png)

---

## Quick start

You need Python 3.10 or newer and [uv](https://docs.astral.sh/uv/getting-started/installation/).

```bash
git clone https://github.com/MuaazTasawar/autonomair.git
cd autonomair
uv sync
uv run autonomair full --dashboard
```

This starts a simulator, flies the full mission and prints a dashboard link to open in your browser.
The simulator is downloaded on first use. Run `uv run autonomair` on its own for an interactive menu.

<details>
<summary><b>Without uv</b></summary>

```bash
python -m venv .venv
source .venv/bin/activate      # Windows: .venv\Scripts\activate
pip install -e .
autonomair full --dashboard
```

This installs the newest compatible dependencies instead of the locked ones.
`python main.py` works too.

</details>

A successful flight looks like this (timestamps removed):

```text
autonomair.simulator: Starting simulator 0
autonomair.core.vehicle: Connected: mode=STABILIZE
autonomair.core.waypoint_mission: Uploaded and verified 4 waypoints
autonomair.core.vehicle: Preflight complete
autonomair.core.vehicle: Mode GUIDED confirmed
autonomair.core.takeoff_land: Armed; climbing to 10.0 m
autonomair.core.takeoff_land: Reached 10.0 m
autonomair.core.vehicle: Mode AUTO confirmed
autonomair.core.waypoint_mission: All waypoints reached
autonomair.core.takeoff_land: Returning to launch
autonomair.core.takeoff_land: Landed and disarmed
Mission 'full' complete.
```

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

| Option | Meaning |
|---|---|
| `--dashboard` | Serve the dashboard while a mission flies |
| `--host`, `--port` | Dashboard address, `127.0.0.1:5000` by default |
| `--speedup 5` | Run the simulator five times faster |
| `--camera 0` | Use a webcam instead of the simulated camera |
| `--preview` | Show the camera view in a window |
| `--config FILE` | Use another configuration file |
| `--connect ADDRESS` | Fly a [real vehicle](#real-vehicles) |
| `--log-level`, `--log-file` | More or less detail; also write to a rotating file |

| Exit code | Meaning |
|---|---|
| `0` | Success |
| `1` | The mission failed |
| `2` | Bad configuration or options |
| `130` | Interrupted |

---

## Architecture

### System overview

```mermaid
flowchart LR
    OP(["Operator"])
    BR["Browser<br/>dashboard page"]

    subgraph APP["AutonomAir process"]
        CLI["CLI and menu"]
        MIS["Missions<br/>sequence and recovery"]
        MON["Safety monitor<br/>own thread, every 0.5 s"]
        WEB["Dashboard server<br/>Flask, Socket.IO, gevent"]
        DK["DroneKit<br/>vehicle state and commands"]
    end

    subgraph VEH["Vehicle"]
        AP["ArduPilot<br/>simulator by default"]
    end

    OP --> CLI --> MIS
    OP --> BR
    BR <-->|"WebSocket + token"| WEB
    MIS --> DK
    MON -->|"RTL or LAND"| DK
    WEB --> DK
    DK <-->|"MAVLink"| AP
```

The mission, the safety monitor and the dashboard can each command the vehicle. They never have to
coordinate, because the **flight mode is the single source of truth**: a mission checks the mode
constantly, and stops sending commands as soon as someone else has changed it.

### Modules

```mermaid
flowchart TB
    CLI["cli"] --> MIS["missions"]
    CLI --> SIM["simulator"]
    CLI --> DASH["dashboard"]
    MIS --> SW["swarm"]
    MIS --> VIS["vision"]
    MIS --> CORE["core"]
    SW --> CORE
    VIS --> CORE
    DASH --> CORE
    CORE --> BASE["config, errors, geo"]
```

| Module | Responsibility |
|---|---|
| [`cli.py`](autonomair/cli.py) | Options, menu, exit codes |
| [`missions.py`](autonomair/missions.py) | Complete missions and in-flight recovery |
| [`simulator.py`](autonomair/simulator.py) | Starts and stops simulator processes |
| [`core/`](autonomair/core) | Vehicle commands, takeoff, landing, waypoints, safety monitor |
| [`vision/`](autonomair/vision) | Cameras, target detection, landing controller |
| [`swarm/`](autonomair/swarm) | Formation geometry and coordination |
| [`dashboard/`](autonomair/dashboard) | Web server, telemetry stream, page |
| [`config.py`](autonomair/config.py) | Typed settings, validated on load |

### A waypoint mission, step by step

```mermaid
sequenceDiagram
    autonumber
    participant M as Mission
    participant S as Safety monitor
    participant V as ArduPilot

    M->>S: start watching
    M->>V: download home position
    M->>M: check every waypoint against the geofence
    M->>V: upload mission, read it back, compare
    M->>V: preflight: GPS, EKF, battery, parameters
    M->>V: GUIDED, arm, take off
    V-->>M: target altitude reached
    M->>V: AUTO
    loop until the last waypoint
        V-->>M: mode, mission item, heartbeat
        S->>V: check battery, fence, altitude, link
    end
    M->>V: RTL
    V-->>M: landed and disarmed
    M->>S: stop
```

Everything that can reject a mission happens in steps 1 to 5, before the motors start.

---

## Safety model

### What happens when something goes wrong

| Situation | Response |
|---|---|
| Not ready, low battery, no home position, waypoint outside the fence | Never arms |
| Battery at 20%, or geofence or altitude limit crossed | Return to launch |
| Battery at 10% | Land immediately |
| Error, Ctrl+C or SIGTERM in flight | Return to launch, wait for landing |
| Camera stops working while landing | Return to launch |
| Landing target lost | Hold position, then land in place |
| Pilot or dashboard changes the mode | Mission stops and sends nothing more |
| Vehicle link lost | Mission fails; the autopilot's own failsafe must act |

The percentages are defaults and can be [configured](#configuration).

### The safety monitor

```mermaid
flowchart LR
    ARM(["Vehicle arms"]) --> W["<b>Watching</b><br/>checks every 0.5 s"]
    W -->|"limit crossed"| R["<b>Requesting</b><br/>sends RTL or LAND<br/>until confirmed"]
    R -->|"vehicle reports<br/>the new mode"| C["<b>Confirmed</b><br/>a pilot may<br/>take over"]
    C -->|"battery now critical"| R
    C --> D(["Vehicle disarms,<br/>monitor resets"])
```

After confirmation, the same breach is not enforced twice in one flight; only a more severe one is.
Each check runs on its own, so one failing sensor cannot disable the others.

### Recovery

```mermaid
flowchart TD
    F["Mission fails"] --> A{"Still armed?"}
    A -->|no| E["Report the error"]
    A -->|yes| B{"Already in RTL or LAND?"}
    B -->|yes| W["Wait for landing"]
    B -->|no| C{"Did someone else<br/>change the mode?"}
    C -->|yes| P["Leave them in control"]
    C -->|no| R["Request RTL,<br/>then LAND if refused"]
    R --> W
    W --> E
    P --> E
```

### Real vehicles

`--connect ADDRESS` flies a real vehicle, for example `--connect udp:127.0.0.1:14550`. Repeat it to
fly a swarm. The autopilot's arming checks and failsafes are left alone in this mode; they are
switched off only in the simulator. AutonomAir does set `RTL_ALT` and `WPNAV_RADIUS` from the
configuration. Before trying it:

- Replace the example waypoints, which are near Canberra, Australia.
- Configure ArduPilot's own geofence, battery, RC and ground-station failsafes. This monitor runs on
  your computer and cannot help once the link is gone.
- Precision landing assumes a camera that points straight down and stays level.
- Test with the propellers off, keep a pilot on the RC transmitter, and follow local law.

---

## Precision landing

```mermaid
flowchart LR
    CAM["Camera frame"] --> HSV["HSV colour mask<br/>and clean-up"]
    HSV --> DET["Largest blob<br/>above minimum size"]
    DET --> OFF["Pixels to metres<br/>altitude and field of view"]
    OFF --> ROT["Rotate by heading<br/>into north and east"]
    ROT --> PID["PID controller<br/>speed limited"]
    PID --> VEL["Velocity command"]
    VEL --> DR["Drone moves"]
    DR -.->|"next frame"| CAM
```

The drone descends only while it is inside a cone above the pad that narrows as it gets lower. At
1 m the pad fills the view, so ArduPilot's own LAND mode finishes the job.

A webcam (`--camera 0`) finds the target but cannot close the loop: its picture does not change when
the *simulated* drone moves, so an off-centre target makes the drone drift slowly.

## Swarm

Formations are defined relative to the lead drone, which holds its position, so a formation can be
corrected continuously without drifting. Neighbours are at least `formation_spacing` apart, and each
drone keeps its own altitude layer, also on the way home.

| Formation | Shape |
|---|---|
| `line` | One behind another |
| `triangle` | Rows of 1, 2, 3... behind the lead |
| `v_shape` | Two arms trailing the lead |
| `circle` | Evenly spaced, with the lead at the front |

The hold time of each formation starts when every drone is in position. Every drone has its own safety
monitor. If one leaves the formation, or never reaches its place, the whole swarm returns.

---

## Dashboard

```bash
uv run autonomair full --dashboard
```

Open the printed link. It contains a one-time access token, in a part of the address that browsers
do not send to servers.

```mermaid
sequenceDiagram
    autonumber
    participant B as Browser
    participant D as Dashboard server
    participant V as Vehicle

    B->>D: GET / (public page, no data)
    B->>D: Socket.IO connect with token
    alt wrong or missing token
        D-->>B: refused, ask for a token
    else correct token
        D-->>B: connected
        loop twice a second
            V-->>D: vehicle state
            D-->>B: telemetry
        end
        B->>D: command: disarm
        D->>D: is the drone flying?
        D-->>B: refused, use LAND
    end
```

| Command | Rule |
|---|---|
| RTL, Land | Always accepted |
| Arm | Asks for confirmation; the vehicle must be ready |
| Disarm | Refused in flight, or when the altitude is unknown |

| Endpoint | Access | Returns |
|---|---|---|
| `GET /` | Public | The page |
| `GET /healthz` | Public | `{"status": "ok"}` |
| `GET /api/telemetry` | `Authorization: Bearer <token>` | One snapshot as JSON; unknown readings are `null` |

- Set `AUTONOMAIR_DASHBOARD_TOKEN` (16 characters or more) to use a fixed token. It is required when
  `--host` is anything other than this machine.
- The server speaks plain HTTP. Put it behind a TLS reverse proxy before exposing it to a network.

## Configuration

Settings live in [`config/mission_params.json`](config/mission_params.json). Choose another file with
`--config` or `AUTONOMAIR_CONFIG`. Unknown keys are rejected, so a misspelt limit never silently
falls back to its default. Distances are metres, speeds m/s and times seconds.

| Setting | Default | Meaning |
|---|---|---|
| `takeoff_altitude`, `default_altitude` | 10, 10 | Climb altitude; altitude for single-point flights |
| `rtl_altitude` | 15 | Altitude for the return to launch |
| `default_airspeed` | 5 | Speed for single-point flights |
| `waypoints` | 4 points | The mission; must fit inside the geofence |
| `waypoint_acceptance_radius` | 2 | How close counts as reached |
| `geofence_radius`, `max_altitude` | 500, 120 | Crossing either triggers a return |
| `battery_failsafe_percent` | 20 | Return to launch at this level |
| `battery_critical_percent` | 10 | Land immediately at this level |
| `link_timeout` | 5 | Heartbeat silence that counts as a lost link |
| `preflight_timeout`, `climb_timeout` | 60, 60 | Time allowed to get ready, and to climb |
| `waypoint_timeout`, `landing_timeout` | 120, 180 | Time allowed per waypoint, and to land |

<details>
<summary><b>Swarm and vision settings</b></summary>

| Setting | Default | Meaning |
|---|---|---|
| `swarm_size` | 3 | Number of simulated drones |
| `formation_spacing` | 10 | Distance between neighbours |
| `formation_altitude_step` | 2 | Vertical gap between drones |
| `target_color_lower`, `target_color_upper` | `[25,40,40]`, `[95,255,255]` | Target colour range in OpenCV HSV |
| `camera_hfov_deg` | 62 | Horizontal field of view of the camera |
| `landing_max_speed` | 1.0 | Sideways speed limit |
| `landing_descent_speed` | 0.5 | Descent speed while centred |
| `landing_kp`, `landing_ki`, `landing_kd` | 0.5, 0.02, 0.1 | Controller gains |
| `target_lost_timeout` | 10 | How long to wait for a lost target |

</details>

| Environment variable | Purpose |
|---|---|
| `AUTONOMAIR_CONFIG` | Path of the configuration file |
| `AUTONOMAIR_DASHBOARD_TOKEN` | Fixed dashboard token |

## Docker

```bash
cp .env.example .env    # then set a token in .env
docker compose up --build
```

Open <http://localhost:5000> and paste the token. To fly a mission instead:

```bash
docker compose run --rm autonomair full --speedup 5
```

The container runs as an ordinary user. Compose allows three minutes to stop, so that a drone in
flight can return and land.

---

## Testing and quality

```bash
uv run pytest            # unit tests, about a minute
uv run pytest -m sitl    # real simulator flights, about 8 minutes
uv run ruff check . && uv run ruff format --check . && uv run mypy
```

| Layer | What it covers |
|---|---|
| Unit | All logic against a fake vehicle and clock, including the failure paths |
| Simulator | Takeoff at normal speed, repeated missions, geofence, low battery, pad accuracy, swarm spacing |
| Static | Ruff (including security rules) and mypy with typed definitions |

```mermaid
flowchart LR
    P["Push or pull request"] --> L["Lint and types"]
    P --> U["Unit tests<br/>Linux and Windows<br/>Python 3.10 to 3.13"]
    L --> S["Simulator flights"]
    U --> S
    L --> D["Docker build<br/>and smoke test"]
    U --> D
```

CI fails when unit-test coverage drops below 80%. Dependencies are locked, GitHub Actions are pinned
to commits, and Dependabot proposes updates every week.

## Repository layout

```text
autonomair/
├── autonomair/
│   ├── cli.py                    Command line and menu
│   ├── missions.py               Complete missions and recovery
│   ├── simulator.py              Simulator processes
│   ├── config.py                 Typed, validated settings
│   ├── errors.py  geo.py  log.py
│   ├── core/
│   │   ├── vehicle.py            Modes, preflight, velocity, waiting
│   │   ├── takeoff_land.py
│   │   ├── waypoint_mission.py
│   │   └── safety_monitor.py
│   ├── vision/
│   │   ├── cameras.py            Webcam and simulated camera
│   │   ├── target_detector.py
│   │   └── precision_land.py
│   ├── swarm/
│   │   ├── formation_controller.py
│   │   └── swarm_coordinator.py
│   └── dashboard/
│       ├── app.py                Access control and commands
│       ├── telemetry_stream.py
│       ├── static/  templates/
├── config/mission_params.json
├── tests/unit/  tests/integration/
├── docs/
├── Dockerfile  compose.yaml
└── pyproject.toml  uv.lock
```

## Troubleshooting

| Message | What to do |
|---|---|
| `Port 5760 is in use; is another simulator running?` | Stop the other simulator. After a crash, end the leftover `apm` process. |
| `Battery at N% is too low to take off` | The simulated battery really drains. Restart for a full one. |
| `Vehicle is not armable (check GPS fix and EKF)` | The simulator needs time to find its position. Try again, or raise `preflight_timeout`. |
| `Set AUTONOMAIR_DASHBOARD_TOKEN before exposing the dashboard` | Set a token, or drop `--host`. |
| `Unknown configuration keys` | Check the spelling. Version 1 files used `sitl_instances`; it is now `swarm_size`. |
| `Cannot open camera 0` | Leave out `--camera` to use the simulated camera. |

## Known limitations

- **Simulation only.** Nothing here has flown on hardware.
- **DroneKit is no longer actively developed.** AutonomAir patches it for current Python versions at import.
- **An old autopilot.** `dronekit-sitl` provides ArduCopter 3.3, and downloads it over plain HTTP
  without a checksum. Run it on a trusted network.
- **The geofence lives on your computer.** It cannot act once the link is lost.
- **The dashboard needs the internet** for Leaflet, Socket.IO and map tiles, and shows one vehicle.

## Roadmap

- [ ] Replace DroneKit and ArduCopter 3.3 with maintained equivalents
- [ ] Upload the geofence to the autopilot, so it holds without a link
- [ ] Show the whole swarm on the dashboard
- [ ] Rehearse on hardware with the propellers off

[`docs/production-plan.md`](docs/production-plan.md) explains the reasoning behind the design, and
[`CHANGELOG.md`](CHANGELOG.md) lists what changed.

## License

[MIT](LICENSE)
