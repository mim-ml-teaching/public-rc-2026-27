"""Fixed data types shared by the vision, estimation, and control tasks."""

from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


@dataclass
class CameraCalibration:
    """Known camera mount and tag block geometry from the scene description."""

    intrinsics: np.ndarray
    body_from_camera: np.ndarray  # OpenCV camera axes to drone body axes
    camera_offset: np.ndarray  # camera origin in drone body axes (m)
    marker_blocks: dict[int, tuple[np.ndarray, np.ndarray]]  # center, half-size in gate axes
    tag_to_gate: dict[int, int]  # ArUco tag ID -> gate ID in course order


@dataclass
class GateObservation:
    """Drone-to-gate vector (m), optical depth (m), and number of visible tags."""

    position: np.ndarray
    depth: float
    marker_count: int

    def in_level_frame(self, attitude: Rotation) -> "GateObservation":
        return GateObservation(attitude.apply(self.position), self.depth, self.marker_count)


@dataclass
class GateEstimate:
    """Drone-to-gate position (m), relative velocity (m/s), and time since update (s)."""

    position: np.ndarray
    velocity: np.ndarray
    seconds_since_observation: float


@dataclass
class DroneStateEstimate:
    """Translation in initial level axes, with rotational estimates.
    IMPORTANT: You DO NOT need to fill out those fields. You can leave them as None if you do not need them."""

    position: np.ndarray | None = None # displacement from start (m)
    velocity: np.ndarray | None = None # m/s
    acceleration: np.ndarray | None = None # gravity-compensated linear acceleration (m/s²)
    attitude: Rotation | None = None  # maps body axes into initial level axes
    angular_velocity: np.ndarray | None = None  # body axes (rad/s)
    angular_acceleration: np.ndarray | None = None  # body axes (rad/s²)


@dataclass
class ImuEstimate:
    """From a level, stationary start. Angular rate is in body axes (rad/s).
    Velocity (m/s) and gravity-compensated acceleration (m/s²) use initial level axes.
    """

    attitude: Rotation
    angular_rate: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
