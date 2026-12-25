# Production plan

## Problem statement

How might we turn a working simulator demo into software whose flights can be trusted, checked by
machines and run by someone else?

**For:** developers who run, review or extend AutonomAir. **Success:** a fresh clone flies with
two commands, no failure leaves a drone in the air, and CI proves both.

## Directions considered

| Direction | Verdict |
|---|---|
| Add tooling only (CI, Docker, linting) around the existing code | Rejected. It would certify unsafe behaviour. |
| **Fix flight safety first, then package, secure and automate** | **Chosen.** The audit found defects that matter more than tooling. |
| Rewrite on MAVSDK with a current ArduPilot | Deferred. It is the right long-term move, but replaces every working part at once. |

## Assumptions

| Assumption | How it is checked |
|---|---|
| Failsafes work, not just exist | Simulator tests breach the geofence and the battery limit |
| Vision steers the right way | A simulated camera closes the loop; the landing must hit the pad |
| DroneKit stays usable | CI runs Python 3.10 to 3.13 |
| Behaviour carries over to real aircraft | **Not checked.** Simulation only |

## Not doing

- **Hardware certification.** It needs an aircraft, a pilot and a test site.
- **User accounts on the dashboard.** One operator token fits one vehicle.
- **Cloud deployment.** The program must run near the vehicle it controls.
- **A mission database.** One reviewed JSON file is easier to audit.

## Phases

Every file belongs to exactly one phase. The old modules stay until phase 6, so each commit leaves
a working project.

| Phase | Name | Contents |
|---|---|---|
| 1 | Foundation | Packaging, locked dependencies, config, errors, logging, geodesy |
| 2 | Flight core | Vehicle commands, takeoff, waypoints, safety monitor |
| 3 | Vision | Cameras, detector, landing controller |
| 4 | Swarm | Formation geometry, coordination |
| 5 | Dashboard | Authentication, telemetry, web page |
| 6 | Missions and CLI | Recovery, simulator, commands; removes the old modules |
| 7 | Simulator tests | Real flights under test |
| 8 | Delivery | CI, Docker, Dependabot |
| 9 | Documentation | README, changelog, this plan |

## Next

1. Replace DroneKit and ArduCopter 3.3 with maintained equivalents.
2. Upload the geofence to the autopilot, so it holds without a link.
3. Rehearse on hardware with the propellers off.
