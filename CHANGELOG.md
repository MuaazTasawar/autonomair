# Changelog

## 2.0.1

### Fixed

- Missions could stop with `LinkLostError` while arming at normal simulator speed. ArduCopter sends
  no heartbeat while it calibrates, and that pause was mistaken for a lost link.
- Swarm formations were held from the moment they were commanded, so a short hold could end with drones
  still on their way. The hold now starts when every drone is in position, and a drone that never gets
  there ends the mission.

## 2.0.0

### Fixed: flight safety

- The geofence did nothing in the takeoff and precision-landing missions, because the home position
  was never loaded.
- The second waypoint mission in a session gained an extra waypoint at ground level.
- A mission interrupted by a failsafe, or one that stalled, was reported as complete.
- Steps that failed (arming checks, climbing, mode changes) printed a warning and carried on.
- Precision landing steered along the wrong axes, ignored the heading, cut altitudes to whole
  metres, and could override a failsafe.
- A failsafe was sent again every second, even after the vehicle obeyed or a pilot took over.
- Swarm drones all flew at one altitude. Errors in one drone's thread were lost.
- The circle formation drifted, and the V formation was lopsided.
- Arming checks and failsafes were disabled on every vehicle, not only in the simulator.

### Fixed: other

- The pinned dependencies did not install on Python 3.13, and `future` was missing.
- The attitude indicator showed roll and pitch the wrong way round.
- Unknown telemetry was shown as zero.

### Security

- The dashboard accepted commands from anyone on the network and from any website. It now needs a
  token, accepts only its own pages, and listens on this machine unless told otherwise.
- The dashboard can no longer disarm a vehicle in flight.
- Removed the hard-coded Flask secret. Added a content security policy and script integrity checks.

### Added

- `autonomair` command with subcommands, exit codes, logging and `--connect`.
- Simulated camera, critical-battery landing, altitude limit, and `--dashboard` during missions.
- Unit tests, simulator tests, CI, Docker image and locked dependencies.

### Changed

- Code moved into the `autonomair` package. `import core` is now `import autonomair.core`.
- `config/mission_params.json` rejects unknown keys. `sitl_instances` became `swarm_size`.
- Precision landing uses the simulated camera by default. Pass `--camera 0` for a webcam.
- The menu no longer has "Run tests". Use `uv run pytest`.

## 1.0.1

- First public version.
