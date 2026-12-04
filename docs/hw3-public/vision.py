"""Measure gate centers from the simulated front camera."""

import numpy as np

from interfaces import CameraCalibration, GateObservation


class GateCamera:
    def __init__(self, calibration: CameraCalibration) -> None:
        self.calibration = calibration
        ### TODO: You can define your own variables in the constructor if you need them.
        ### END TODO

    def detect(self, frame: np.ndarray) -> dict[int, GateObservation]:
        """Estimate visible gate centers in body axes from one RGB frame."""
        ### TODO
        ### END TODO
