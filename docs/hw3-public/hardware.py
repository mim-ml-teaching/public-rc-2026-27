"""Fixed X2 calibration, IMU integration and RPM-driven rotors."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from interfaces import CameraCalibration, ImuEstimate

FRONT_CAMERA = "front_camera"
WIDTH, HEIGHT = 640, 480
DEFAULT_GYRO_NOISE_STD = 0.005  # rad/s per sample
DEFAULT_ACCEL_NOISE_STD = 0.1  # m/s² per sample
DEFAULT_ACCEL_BIAS_STD = 0.05  # m/s² per axis, sampled once per run


def gate_names(model: mujoco.MjModel) -> tuple[str, ...]:
    """Gate bodies end in _gate and appear in course order in the scene XML."""
    return tuple(body.name for i in range(model.nbody)
                 if (body := model.body(i)).name.endswith("_gate"))


def camera_calibration(model: mujoco.MjModel) -> CameraCalibration:
    camera = model.camera(FRONT_CAMERA)
    focal = HEIGHT / (2 * np.tan(np.radians(camera.fovy.item()) / 2))
    intrinsics = np.array([[focal, 0, WIDTH / 2], [0, focal, HEIGHT / 2], [0, 0, 1]])
    mount = Rotation.from_quat(camera.quat[[1, 2, 3, 0]]).as_matrix()
    # OpenCV uses right, down, forward. MuJoCo uses right, up, backward.
    body_from_camera = mount @ np.diag([1.0, -1.0, -1.0])
    blocks = {}
    tag_to_gate = {}
    for gate, name in enumerate(gate_names(model)):
        body = model.body(name)
        for geom in range(body.geomadr.item(), body.geomadr.item() + body.geomnum.item()):
            material = model.geom_matid[geom]
            if material < 0:
                continue
            # The tag material mat_N carries ArUco marker N on this gate.
            material_name = model.material(material).name
            if material_name.startswith("mat_"):
                marker = int(material_name.removeprefix("mat_"))
                tag_to_gate[marker] = gate
                blocks[marker] = (model.geom_pos[geom].copy(), model.geom_size[geom].copy())
    return CameraCalibration(intrinsics, body_from_camera, camera.pos.copy(), blocks, tag_to_gate)


class InertialSensor:
    """Integrate the ideal gyro and accelerometer, starting level and at rest."""

    def __init__(self, gravity: np.ndarray) -> None:
        self.gravity = gravity.copy()
        self.estimate = ImuEstimate(Rotation.identity(), np.zeros(3), np.zeros(3), np.zeros(3))

    def advance(self, angular_rate: np.ndarray, specific_force: np.ndarray, dt: float) -> None:
        estimate = self.estimate
        halfway = estimate.attitude * Rotation.from_rotvec(0.5 * dt * angular_rate)
        acceleration = halfway.apply(specific_force) + self.gravity
        self.estimate = ImuEstimate(
            estimate.attitude * Rotation.from_rotvec(dt * angular_rate),
            angular_rate.copy(),
            estimate.velocity + acceleration * dt,
            acceleration,
        )


class NoisyInertialSensor(InertialSensor):
    """Add sample noise and a fixed accelerometer offset in body axes before integration."""

    def __init__(
        self, gravity: np.ndarray, rng: np.random.Generator,
        gyro_noise_std: float = DEFAULT_GYRO_NOISE_STD,
        accel_noise_std: float = DEFAULT_ACCEL_NOISE_STD,
        accel_bias_std: float = DEFAULT_ACCEL_BIAS_STD,
    ) -> None:
        super().__init__(gravity)
        if not all(np.isfinite(std) and std >= 0 for std in (gyro_noise_std, accel_noise_std, accel_bias_std)):
            raise ValueError("IMU standard deviations must be finite and nonnegative")
        # A separate stream keeps the white-noise sequence identical across bias settings.
        self.accel_bias = rng.spawn(1)[0].normal(0.0, accel_bias_std, 3)
        self.rng = rng
        self.gyro_noise_std = gyro_noise_std
        self.accel_noise_std = accel_noise_std

    def advance(self, angular_rate: np.ndarray, specific_force: np.ndarray, dt: float) -> None:
        gyro = angular_rate + self.rng.normal(0.0, self.gyro_noise_std, 3)
        accel = specific_force + self.accel_bias + self.rng.normal(0.0, self.accel_noise_std, 3)
        super().advance(gyro, accel, dt)


class Motors:
    """Apply four speed magnitudes to MuJoCo's thrust actuators."""

    def __init__(self, model: mujoco.MjModel) -> None:
        body = model.body("x2")
        self.ids = [model.actuator(f"thrust{i}").id for i in range(1, 5)]
        self.thrust_per_rpm_squared = 1e-7  # N/RPM²
        self.max_rpm = np.sqrt(model.actuator_ctrlrange[self.ids, 1] / self.thrust_per_rpm_squared)
        trim_thrust = -body.mass.item() * model.opt.gravity[2] / 4
        self.trim_rpm = float(np.sqrt(trim_thrust / self.thrust_per_rpm_squared))

    def apply(self, data: mujoco.MjData, rpm: np.ndarray) -> None:
        """Motor order is thrust1..thrust4. Rotor direction is fixed by the model."""
        if rpm.shape != (4,) or not np.isfinite(rpm).all():
            raise ValueError("Expected four finite motor RPMs in thrust1..thrust4 order")
        speeds = np.clip(rpm, 0.0, self.max_rpm)
        data.ctrl[self.ids] = self.thrust_per_rpm_squared * speeds**2
