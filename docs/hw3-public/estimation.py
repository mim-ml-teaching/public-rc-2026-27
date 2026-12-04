"""Relative position and velocity filter with inertial input."""

import numpy as np

from interfaces import DroneStateEstimate, GateEstimate, GateObservation, ImuEstimate


class KalmanFilter:
    """You need to implement a Kalman filter. It is up to you to define what it estimates and which variables it bases those estimates on.
    This class is DELIBERATELY empty to give you full control over it."""

    ### TODO
    ### END TODO


class NaiveEstimator:
    """Report every visible gate at its measured position, in initial level axes.
    This is just an example estimator that does no processing to show you the interface."""

    def __init__(self) -> None:
        self._previous_positions: dict[int, np.ndarray] = {}

    def step(
        self, observations: dict[int, GateObservation], dt: float, imu: ImuEstimate
    ) -> tuple[dict[int, GateEstimate], DroneStateEstimate | None]:
        """Use a raw two-frame velocity difference when both measurements exist."""
        gate_estimates = {}
        for gate, observation in observations.items():
            position = observation.position
            previous = self._previous_positions.get(gate)
            velocity = np.zeros(3) if previous is None else (position - previous) / dt
            gate_estimates[gate] = GateEstimate(position.copy(), velocity, seconds_since_observation=0.0)

        self._previous_positions = {gate: obs.position.copy() for gate, obs in observations.items()}
        return gate_estimates, None


class GateEstimator(NaiveEstimator):
    """Use gate observations and IMU data to estimate the gates, the drone, or both.
    You DO NOT need to return all the estimates. You can just calculate any subset of them—what you need in control.py."""

    def __init__(self, camera_forward_body: np.ndarray) -> None:
        super().__init__()
        ### TODO
        ### END TODO



    def step(
        self, observations: dict[int, GateObservation], dt: float, imu: ImuEstimate
    ) -> tuple[dict[int, GateEstimate], DroneStateEstimate | None]:
        """Return (gate_estimates, drone_state). Use {} or None for an unavailable estimate."""

        ### TODO
        ### END TODO
