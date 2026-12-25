"""Vision-guided landing: steer over a target while descending, then hand over to LAND."""

import logging
import math
import time
from typing import Any

import cv2

from autonomair import geo
from autonomair.config import MissionConfig
from autonomair.core.vehicle import altitude, require_mode, send_velocity, set_mode
from autonomair.errors import FlightError
from autonomair.vision.cameras import Camera, Frame
from autonomair.vision.target_detector import Detection, TargetDetector, annotate

log = logging.getLogger(__name__)

HANDOVER_ALTITUDE = 1.0  # below this the target fills the view, so LAND finishes the job
MAX_BAD_FRAMES = 30
MAX_STEP = 0.5  # seconds; caps the effect of a stalled camera on the controller


class VelocityPID:
    """Turns a position error in metres into a velocity, limited to ``max_speed``."""

    def __init__(self, kp: float, ki: float, kd: float, max_speed: float) -> None:
        self.kp, self.ki, self.kd, self.max_speed = kp, ki, kd, max_speed
        self.reset()

    def reset(self) -> None:
        self._integral = (0.0, 0.0)
        self._previous: tuple[float, float] | None = None

    def update(self, error: tuple[float, float], dt: float) -> tuple[float, float]:
        previous = self._previous or error
        self._previous = error
        integral = (self._integral[0] + error[0] * dt, self._integral[1] + error[1] * dt)
        north, east = (
            self.kp * error[axis]
            + self.ki * integral[axis]
            + self.kd * (error[axis] - previous[axis]) / dt
            for axis in (0, 1)
        )
        speed = math.hypot(north, east)
        if speed > self.max_speed:
            # Saturated: scale to the limit and do not wind up the integral.
            scale = self.max_speed / speed
            return north * scale, east * scale
        self._integral = integral
        return north, east


class PrecisionLand:
    def __init__(
        self,
        vehicle: Any,
        detector: TargetDetector,
        camera: Camera,
        config: MissionConfig,
        *,
        preview: bool = False,
    ) -> None:
        self.vehicle = vehicle
        self.detector = detector
        self.camera = camera
        self.config = config
        self.preview = preview
        self.pid = VelocityPID(
            config.landing_kp, config.landing_ki, config.landing_kd, config.landing_max_speed
        )

    def run(self, max_duration: float = 300) -> bool:
        """Guide the vehicle down and switch it to LAND.

        Returns whether the target was followed all the way down. False means the target
        was lost or time ran out, and the vehicle is landing where it was.
        """
        set_mode(self.vehicle, "GUIDED")
        try:
            on_target = self._track(max_duration)
        finally:
            if self.preview:
                cv2.destroyAllWindows()
        set_mode(self.vehicle, "LAND")
        return on_target

    def _track(self, max_duration: float) -> bool:
        started = last_seen = last_step = time.monotonic()
        bad_frames = 0
        while True:
            # Checked before every command so a failsafe or a pilot is never overridden.
            require_mode(self.vehicle, "GUIDED", link_timeout=self.config.link_timeout)
            now = time.monotonic()
            if now - started > max_duration:
                log.warning("Precision landing timed out; landing here")
                return False

            frame = self.camera.read()
            if frame is None:
                bad_frames += 1
                send_velocity(self.vehicle, 0, 0, 0)
                if bad_frames >= MAX_BAD_FRAMES:
                    raise FlightError("The camera stopped delivering frames")
                time.sleep(0.05)
                continue
            bad_frames = 0

            detection = self.detector.detect(frame)
            if self.preview and not self._show(frame, detection):
                log.warning("Precision landing cancelled from the preview; landing here")
                return False

            if detection is None:
                self.pid.reset()
                send_velocity(self.vehicle, 0, 0, 0)
                if now - last_seen > self.config.target_lost_timeout:
                    log.warning("Target lost; landing here")
                    return False
            else:
                last_seen = now
                alt = altitude(self.vehicle)
                if alt <= HANDOVER_ALTITUDE:
                    log.info("Over the target at %.1f m; handing over to LAND", alt)
                    return True
                self._steer(frame, detection, alt, min(max(now - last_step, 0.01), MAX_STEP))
            last_step = now
            time.sleep(0.05)

    def _steer(self, frame: Frame, detection: Detection, alt: float, dt: float) -> None:
        forward, right = self.ground_offset(frame, detection, alt)
        north, east = self.pid.update(geo.rotate(forward, right, self.vehicle.heading), dt)
        # Descend only inside a cone around the target that narrows with altitude.
        centered = math.hypot(forward, right) < max(0.3, 0.1 * alt)
        down = self.config.landing_descent_speed if centered else 0.0
        send_velocity(self.vehicle, north, east, down)
        log.debug("offset=(%.2f, %.2f) m alt=%.1f m down=%.1f", forward, right, alt, down)

    def ground_offset(self, frame: Frame, detection: Detection, alt: float) -> tuple[float, float]:
        """Metres forward and right from the vehicle to the target.

        Assumes a camera that points straight down with the top of the image forward.
        """
        height, width = frame.shape[:2]
        metres_per_pixel = alt * math.tan(math.radians(self.config.camera_hfov_deg) / 2) * 2 / width
        right = (detection.cx - width / 2) * metres_per_pixel
        forward = (height / 2 - detection.cy) * metres_per_pixel
        return forward, right

    def _show(self, frame: Frame, detection: Detection | None) -> bool:
        """Draw the preview window. Returns False when the user pressed Q."""
        try:
            cv2.imshow("Precision landing", annotate(frame, detection))
            return cv2.waitKey(1) & 0xFF != ord("q")
        except cv2.error:
            log.warning("No display available; continuing without a preview")
            self.preview = False
            return True
