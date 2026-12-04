"""Sensor-based flight control for stationary gates."""

import numpy as np

from interfaces import DroneStateEstimate, GateEstimate, ImuEstimate



class FlightController:
    """Fly through gate IDs 0 to gate_count - 1 in order. The selected scene sets gate_count.
    You may reuse your HW2 PID controller.
    """

    def __init__(self, trim_rpm: float, gate_count: int) -> None:
        # target may equal gate_count once finished is True.
        self.target = 0
        self.finished = False
        ### TODO
        ### END TODO

    def step(
        self, gate_estimates: dict[int, GateEstimate], imu: ImuEstimate, dt: float,
        drone_state: DroneStateEstimate | None = None,
    ) -> np.ndarray:
        """Use the estimates from your estimator to return four RPMs in thrust1..thrust4 order."""
        ### TODO
        ### END TODO
