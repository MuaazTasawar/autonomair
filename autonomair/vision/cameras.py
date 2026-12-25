"""Frame sources for precision landing: a real camera, or one rendered from simulation."""

import math
from typing import Any, Protocol

import cv2
import numpy as np
from numpy.typing import NDArray

from autonomair import geo
from autonomair.errors import FlightError

Frame = NDArray[np.uint8]


class Camera(Protocol):
    def read(self) -> Frame | None:
        """The latest BGR frame, or None if one could not be captured."""

    def close(self) -> None: ...


class OpenCVCamera:
    def __init__(self, index: int = 0) -> None:
        self._capture = cv2.VideoCapture(index)
        if not self._capture.isOpened():
            self._capture.release()
            raise FlightError(f"Cannot open camera {index}")
        self._capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # steer on fresh frames, not queued ones

    def read(self) -> Frame | None:
        ok, frame = self._capture.read()
        return frame.astype(np.uint8, copy=False) if ok else None

    def close(self) -> None:
        self._capture.release()


class SimulatedCamera:
    """Renders what a downward camera would see of a green pad at a fixed coordinate.

    It closes the control loop in simulation, which a webcam cannot do because the
    image it returns does not change when the simulated vehicle moves.
    """

    def __init__(
        self,
        vehicle: Any,
        target: tuple[float, float],
        hfov_deg: float,
        size: tuple[int, int] = (640, 480),
        target_radius_m: float = 0.5,
    ) -> None:
        self.vehicle = vehicle
        self.target = target
        self.size = size
        self.target_radius_m = target_radius_m
        self._half_view = math.tan(math.radians(hfov_deg) / 2)

    def read(self) -> Frame:
        width, height = self.size
        frame = np.full((height, width, 3), 60, dtype=np.uint8)
        here = self.vehicle.location.global_relative_frame
        pixels_per_metre = (width / 2) / (max(here.alt, 0.3) * self._half_view)

        north, east = geo.north_east_m(here.lat, here.lon, *self.target)
        forward, right = geo.rotate(north, east, -self.vehicle.heading)
        center = (
            round(width / 2 + right * pixels_per_metre),
            round(height / 2 - forward * pixels_per_metre),
        )
        radius = max(round(self.target_radius_m * pixels_per_metre), 1)
        cv2.circle(frame, center, radius, (0, 255, 0), cv2.FILLED)
        return frame

    def close(self) -> None:
        """Nothing to release."""
