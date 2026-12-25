import math
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from autonomair import geo
from autonomair.config import MissionConfig
from autonomair.errors import FlightError, MissionAborted
from autonomair.vision import PrecisionLand, SimulatedCamera, TargetDetector
from autonomair.vision.precision_land import VelocityPID
from autonomair.vision.target_detector import annotate

GREEN = (0, 255, 0)


def frame_with_circle(center=None, radius=40, color=GREEN):
    frame = np.zeros((480, 640, 3), dtype=np.uint8)
    if center:
        cv2.circle(frame, center, radius, color, cv2.FILLED)
    return frame


class ScriptedCamera:
    def __init__(self, frame):
        self.frame = frame

    def read(self):
        return self.frame

    def close(self):
        pass


def landing(vehicle, camera, config=None):
    config = config or MissionConfig()
    return PrecisionLand(vehicle, TargetDetector(config), camera, config)


def test_detects_target():
    found = TargetDetector(MissionConfig()).detect(frame_with_circle((200, 100)))
    assert (found.cx, found.cy) == pytest.approx((200, 100), abs=2)


@pytest.mark.parametrize(
    "frame",
    [
        frame_with_circle(),
        frame_with_circle((200, 100), radius=5),
        frame_with_circle((200, 100), color=(0, 0, 255)),
    ],
    ids=["empty", "too small", "wrong colour"],
)
def test_ignores_everything_else(frame):
    assert TargetDetector(MissionConfig()).detect(frame) is None


def test_annotate_leaves_the_original_alone():
    frame = frame_with_circle((200, 100))
    before = frame.copy()
    annotate(frame, TargetDetector(MissionConfig()).detect(frame))
    assert np.array_equal(frame, before)


@pytest.mark.parametrize(
    ("pixel", "heading", "expected"),
    [
        ((320, 100), 0, (1, 0)),  # top of the image is ahead: north
        ((600, 240), 0, (0, 1)),  # right of the image: east
        ((320, 100), 90, (0, 1)),  # ahead while facing east
        ((600, 240), 90, (-1, 0)),  # right while facing east
    ],
)
def test_steers_towards_the_target(airborne, pixel, heading, expected):
    airborne.heading = heading
    config = MissionConfig()
    frame = frame_with_circle(pixel, radius=30)
    controller = landing(airborne, None)
    controller._steer(frame, TargetDetector(config).detect(frame), 10.0, 0.1)
    north, east, down = airborne.velocities_sent[-1]
    speed = math.hypot(north, east)
    assert (north / speed, east / speed) == pytest.approx(expected, abs=0.05)
    assert down == 0  # off centre, so no descent


def test_ground_offset_scale(airborne):
    # At 10 m with a 62 degree lens the image edge is 10 * tan(31 deg) = 6.0 m away.
    controller = landing(airborne, None)
    detection = SimpleNamespace(cx=640, cy=240)
    offset = controller.ground_offset(frame_with_circle(), detection, 10.0)
    assert offset == pytest.approx((0, 6.01), abs=0.01)


def test_pid_limits_speed_and_does_not_wind_up():
    pid = VelocityPID(kp=0.5, ki=1.0, kd=0, max_speed=1.0)
    for _ in range(1000):
        assert math.hypot(*pid.update((30, 40), 0.1)) == pytest.approx(1.0)
    assert pid.update((0, 0), 0.1) == pytest.approx((0, 0))


@pytest.mark.parametrize("heading", [0, 137])
def test_lands_on_a_simulated_target(airborne, heading):
    airborne.heading = heading
    config = MissionConfig()
    target = geo.offset(airborne.lat, airborne.lon, 3, -2)
    camera = SimulatedCamera(airborne, target, config.camera_hfov_deg)
    assert landing(airborne, camera, config).run() is True
    assert airborne.mode.name == "LAND"
    assert geo.distance_m(airborne.lat, airborne.lon, *target) < 0.5


def test_lost_target_holds_then_lands(airborne):
    assert landing(airborne, ScriptedCamera(frame_with_circle())).run() is False
    assert set(airborne.velocities_sent) == {(0, 0, 0)}
    assert airborne.mode.name == "LAND"


def test_dead_camera_is_an_error(airborne):
    with pytest.raises(FlightError, match="camera"):
        landing(airborne, ScriptedCamera(None)).run()


def test_failsafe_is_not_overridden(airborne):
    original = airborne.tick

    def tick(dt):
        original(dt)
        if len(airborne.velocities_sent) == 5:
            airborne.mode = SimpleNamespace(name="RTL")

    airborne.tick = tick
    with pytest.raises(MissionAborted):
        landing(airborne, ScriptedCamera(frame_with_circle((320, 240)))).run()
    assert airborne.mode.name == "RTL"
    assert len(airborne.velocities_sent) == 5


def test_missing_display_does_not_stop_the_landing(airborne, monkeypatch):
    def no_display(*args):
        raise cv2.error("no display")

    monkeypatch.setattr(cv2, "imshow", no_display)
    monkeypatch.setattr(cv2, "destroyAllWindows", lambda: None)
    controller = landing(airborne, ScriptedCamera(frame_with_circle((320, 240))))
    controller.preview = True
    assert controller.run() is True
