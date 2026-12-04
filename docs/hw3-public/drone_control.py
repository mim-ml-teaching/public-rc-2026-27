"""Fly the drone through stationary gates using camera and IMU estimates."""

import argparse
from collections.abc import Iterator
from contextlib import ExitStack, contextmanager
import json
from pathlib import Path
from typing import Any, Literal

import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from control import FlightController
from estimation import GateEstimator, NaiveEstimator
from hardware import (
    DEFAULT_ACCEL_BIAS_STD, DEFAULT_ACCEL_NOISE_STD, DEFAULT_GYRO_NOISE_STD, FRONT_CAMERA, HEIGHT, WIDTH,
    InertialSensor, Motors, NoisyInertialSensor, camera_calibration, gate_names,
)
from vision import GateCamera

HERE = Path(__file__).resolve().parent
DRONE = "x2"
MISSING = np.full(3, np.nan)
DEFAULT_IMU: Literal["ideal", "noisy"] = "noisy"
DEFAULT_CAMERA_EVERY = 10
DEFAULT_CAMERA_GAP_SECONDS = 0.5
VIDEO_HEADER = 40
SCENES = {"easy": "scene.xml", "hard": "scene2.xml"}


def create_world(rng: np.random.Generator, rotated: bool, scene: str = "easy") -> mujoco.MjModel:
    model = mujoco.MjModel.from_xml_path(str(HERE / "assets" / SCENES[scene]))
    for name in gate_names(model):
        gate = model.body(name)
        gate.pos[1] += rng.uniform(-0.6, 0.6)
        gate.pos[2] = rng.uniform(gate.pos[2] - 0.3, gate.pos[2] + 0.3)
        if rotated:
            nominal = Rotation.from_quat(gate.quat, scalar_first=True)
            angle = rng.choice([-1, 1]) * rng.uniform(0, 15)
            yaw_offset = Rotation.from_euler("z", angle, degrees=True)
            gate.quat[:] = (nominal * yaw_offset).as_quat(scalar_first=True)
    return model


class FlightEvaluation:
    """Use ground truth to score gate crossings and contacts."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.drone_id = model.body(DRONE).id
        self.gates = gate_names(model)
        self.gate_ids = {model.body(name).id for name in self.gates}
        self.previous = data.body(DRONE).xpos.copy()
        self.crossings = []
        self.contacts = set()

    def observe(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        current = data.body(DRONE).xpos
        for name in self.gates:
            gate = data.body(name)
            world_to_gate = gate.xmat.reshape(3, 3).T
            before = world_to_gate @ (self.previous - gate.xpos)
            after = world_to_gate @ (current - gate.xpos)
            if before[0] > 0 >= after[0]:
                fraction = before[0] / (before[0] - after[0])
                crossing = before + fraction * (after - before)
                # Gate posts form an opening 1.10 m wide by 1.20 m high.
                inside = bool(abs(crossing[1]) < 0.55 and abs(crossing[2]) < 0.60)
                self.crossings.append({
                    "gate": name, "time_s": round(data.time, 2),
                    "lateral_m": round(crossing[1].item(), 3),
                    "vertical_m": round(crossing[2].item(), 3),
                    "inside": inside,
                })
        self.previous = current.copy()
        for contact in data.contact:
            if contact.dist > 0:
                continue
            bodies = model.geom_bodyid[[contact.geom1, contact.geom2]]
            if self.drone_id in bodies:
                other = int(bodies[0] if bodies[0] != self.drone_id else bodies[1])
                if other == 0 or other in self.gate_ids:
                    self.contacts.add(model.body(other).name or "world")

    @property
    def passed(self) -> bool:
        return (
            [crossing["gate"] for crossing in self.crossings if crossing["inside"]] == list(self.gates)
            and not self.contacts
        )


def camera_gap_intervals(seed: int, steps: int, dt: float, seconds: float) -> list[range]:
    """Schedule outages in simulation steps, with 2–4 seconds online before each one."""
    if not np.isfinite(seconds) or seconds < 0:
        raise ValueError("Camera gap duration must be finite and nonnegative")
    if seconds == 0:
        return []
    rng = np.random.default_rng(np.random.SeedSequence(seed, spawn_key=(1,)))
    duration = max(1, round(min(seconds, steps * dt) / dt))
    min_online, max_online = int(np.ceil(2 / dt)), int(np.floor(4 / dt))
    gaps = []
    end = 0
    while end < steps:
        start = end + int(rng.integers(min_online, max_online + 1))
        if start >= steps:
            break
        end = min(start + duration, steps)
        gaps.append(range(start, end))
    return gaps


@contextmanager
def video_writer(path: Path, fps: float) -> Iterator[cv2.VideoWriter]:
    path.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(path), cv2.VideoWriter_fourcc(*"mp4v"), fps, (2 * WIDTH, HEIGHT + VIDEO_HEADER))
    if not writer.isOpened():
        writer.release()
        raise RuntimeError(f"Could not open MP4 output {path}")
    try:
        yield writer
    finally:
        writer.release()


def write_frame(
    writer: cv2.VideoWriter, live: np.ndarray, last_capture: np.ndarray | None,
) -> None:
    canvas = np.zeros((HEIGHT + VIDEO_HEADER, WIDTH * 2, 3), dtype=np.uint8)
    canvas[:VIDEO_HEADER] = (24, 30, 38)
    canvas[VIDEO_HEADER:, :WIDTH] = live
    if last_capture is not None:
        canvas[VIDEO_HEADER:, WIDTH:] = last_capture
    for x, label in ((0, "Ideal camera"), (WIDTH, "Actual camera")):
        cv2.putText(canvas, label, (x + 12, 27), cv2.FONT_HERSHEY_SIMPLEX, 0.58,
                    (255, 255, 255), 1, cv2.LINE_AA)
    writer.write(cv2.cvtColor(canvas, cv2.COLOR_RGB2BGR))


def rmse(raw: np.ndarray, filtered: np.ndarray, truth: np.ndarray) -> dict[str, list[float]] | None:
    valid = np.all(np.isfinite(raw) & np.isfinite(filtered), axis=1)
    if not valid.any():
        return None
    return {
        "raw_m": np.sqrt(np.mean((raw[valid] - truth[valid]) ** 2, axis=0)).tolist(),
        "filtered_m": np.sqrt(np.mean((filtered[valid] - truth[valid]) ** 2, axis=0)).tolist(),
    }


def run(
    rotated: bool, seed: int, output_dir: Path,
    video: bool = False, estimator_name: Literal["kalman", "naive"] = "kalman",
    *, scene: str = "easy", imu_mode: Literal["ideal", "noisy"] = DEFAULT_IMU, camera_every: int = DEFAULT_CAMERA_EVERY,
    gyro_noise_std: float = DEFAULT_GYRO_NOISE_STD, accel_noise_std: float = DEFAULT_ACCEL_NOISE_STD,
    accel_bias_std: float = DEFAULT_ACCEL_BIAS_STD, camera_gap_seconds: float = DEFAULT_CAMERA_GAP_SECONDS,
) -> dict[str, Any]:
    if camera_every < 1:
        raise ValueError("camera_every must be a positive integer")
    model = create_world(np.random.default_rng(seed), rotated, scene)
    gates = gate_names(model)
    data = mujoco.MjData(model)
    calibration = camera_calibration(model)
    camera = GateCamera(calibration)
    estimator = (NaiveEstimator() if estimator_name == "naive"
                 else GateEstimator(calibration.body_from_camera[:, 2]))
    motors = Motors(model)
    controller = FlightController(motors.trim_rpm, len(gates))
    motors.apply(data, np.full(4, motors.trim_rpm))
    mujoco.mj_forward(model, data)

    dt = model.opt.timestep
    max_steps = round(6 * len(gates) / dt)
    gaps = camera_gap_intervals(seed, max_steps, dt, camera_gap_seconds)
    offline = np.zeros(max_steps, dtype=bool)
    for gap in gaps:
        offline[gap.start:gap.stop] = True
    if imu_mode == "noisy":
        # Sample IMU errors independently of the course layout.
        imu_rng = np.random.default_rng(np.random.SeedSequence(seed).spawn(1)[0])
        inertial_sensor = NoisyInertialSensor(
            model.opt.gravity, imu_rng, gyro_noise_std, accel_noise_std, accel_bias_std
        )
    else:
        inertial_sensor = InertialSensor(model.opt.gravity)
    gyro_sensor = data.sensor("body_gyro")
    accel_sensor = data.sensor("body_linacc")
    evaluation = FlightEvaluation(model, data)
    raw_log, filtered_log, truth_log = [], [], []
    label = f"flight_{'rotated' if rotated else 'straight'}_seed{seed}"
    if scene != "easy":
        label += f"_{scene}"
    if imu_mode == "noisy":
        label += f"_noisy_g{gyro_noise_std}_a{accel_noise_std}"
        if accel_bias_std:
            label += f"_b{accel_bias_std}"
    if camera_every != 1:
        label += f"_cam{camera_every}"
    if camera_gap_seconds:
        label += f"_gap{camera_gap_seconds:g}"
    if estimator_name == "naive":
        label += "_naive"
    output_dir.mkdir(parents=True, exist_ok=True)

    with ExitStack() as stack:
        renderer = stack.enter_context(mujoco.Renderer(model, HEIGHT, WIDTH))
        writer = stack.enter_context(
            video_writer(output_dir / f"{label}.mp4", 1 / dt)
        ) if video else None

        camera_samples = 0
        last_capture = None
        for step in range(max_steps):
            body_observations = {}
            capture = step % camera_every == 0 and not offline[step]
            if writer is not None or capture:
                renderer.update_scene(data, camera=FRONT_CAMERA)
                frame = renderer.render()
            if capture:
                last_capture = frame if writer is not None else None
                # Student vision code may annotate its input. Preserve the recording.
                body_observations = camera.detect(frame.copy() if writer is not None else frame)
                camera_samples += 1
            elif offline[step]:
                last_capture = None
            imu = inertial_sensor.estimate
            measurements = {
                gate: observation.in_level_frame(imu.attitude)
                for gate, observation in body_observations.items()
            }
            gate_estimates, drone_state = estimator.step(measurements, dt, imu)
            rpm = controller.step(gate_estimates, imu, dt, drone_state=drone_state)

            target = controller.target
            if controller.finished and target == len(gates):
                target = len(gates) - 1
            gate_name = gates[target]
            measurement = measurements.get(target)
            target_estimate = gate_estimates.get(target)
            position = target_estimate.position if target_estimate is not None else None
            raw_log.append(measurement.position if measurement is not None else MISSING)
            filtered_log.append(position.copy() if position is not None else MISSING)
            truth_log.append(data.body(gate_name).xpos - data.body(DRONE).xpos)
            if writer is not None:
                write_frame(writer, frame, last_capture)
            if controller.finished:
                break

            motors.apply(data, rpm)
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            inertial_sensor.advance(gyro_sensor.data, accel_sensor.data, dt)
            evaluation.observe(model, data)

    raw, filtered, truth = map(np.asarray, (raw_log, filtered_log, truth_log))
    # This is logging added to make it easier for you to debug your solution. Feel free to change it and add new things here.
    # Remember that the solution you send has to work with the original version of drone_control.py.
    summary = {
        "case": label,
        "scene": scene,
        "gate_count": len(gates),
        "estimator": estimator_name,
        "imu": imu_mode,
        "gyro_noise_std": gyro_noise_std if imu_mode == "noisy" else 0.0,
        "accel_noise_std": accel_noise_std if imu_mode == "noisy" else 0.0,
        "accel_bias_std": accel_bias_std if imu_mode == "noisy" else 0.0,
        "accel_bias_body_m_s2": inertial_sensor.accel_bias.tolist() if imu_mode == "noisy" else [0.0, 0.0, 0.0],
        "camera_every": camera_every,
        "camera_gap_seconds": camera_gap_seconds,
        "camera_gaps": [{"start_s": gap.start * dt, "end_s": min(gap.stop, len(raw)) * dt}
                        for gap in gaps if gap.start < len(raw)],
        "camera_samples": camera_samples,
        "samples": len(raw),
        "camera_measurements": int(np.isfinite(raw[:, 0]).sum()),
        # NOTE: Notice that this doesn't take coverage into account. It only scores frames
        # where there were both an observation and a prediction, so this is only a supporting metric.
        "rmse": rmse(raw, filtered, truth),
        "passed": evaluation.passed,
        "crossings": evaluation.crossings,
        "contacts": sorted(evaluation.contacts),
        "finished": controller.finished,
    }
    (output_dir / f"{label}.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scene", choices=SCENES, default="easy", help="course layout (default %(default)s)")
    parser.add_argument("--gates", choices=("straight", "rotated", "both"), default="both",
                        help="use course headings (straight), add up to 15 degrees of yaw (rotated), or run both")
    parser.add_argument("--estimator", choices=("kalman", "naive"), default="kalman")
    parser.add_argument("--imu", choices=("ideal", "noisy"), default=DEFAULT_IMU,
                        help="IMU model (default %(default)s)")
    parser.add_argument("--gyro-noise-std", type=float, default=DEFAULT_GYRO_NOISE_STD,
                        help="noisy IMU gyro standard deviation per sample in rad/s (default %(default)s)")
    parser.add_argument("--accel-noise-std", type=float, default=DEFAULT_ACCEL_NOISE_STD,
                        help="noisy IMU accelerometer standard deviation per sample in m/s² (default %(default)s)")
    parser.add_argument("--accel-bias-std", type=float, default=DEFAULT_ACCEL_BIAS_STD,
                        help="per-axis accelerometer bias std in m/s², drawn once per noisy run (default %(default)s)")
    parser.add_argument("--camera-every", type=int, default=DEFAULT_CAMERA_EVERY, metavar="N",
                        help="sample the camera every N simulation steps, starting at step 0 (default %(default)s)")
    parser.add_argument("--camera-gap-seconds", type=float, default=DEFAULT_CAMERA_GAP_SECONDS,
                        help="camera outage duration in seconds, 0 to disable (default %(default)s)")
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--runs", type=int, default=1, help="number of consecutive seeds")
    parser.add_argument("--output-dir", type=Path, default=HERE / "outputs")
    parser.add_argument("--video", action="store_true", help="record live and sampled camera views side by side at 100 Hz")
    args = parser.parse_args()
    if args.runs < 1 or args.seed < 0:
        parser.error("--runs must be positive and --seed must be nonnegative")
    if args.camera_every < 1:
        parser.error("--camera-every must be a positive integer")
    if not np.isfinite(args.camera_gap_seconds) or args.camera_gap_seconds < 0:
        parser.error("--camera-gap-seconds must be finite and nonnegative")
    if not all(np.isfinite(std) and std >= 0 for std in (args.gyro_noise_std, args.accel_noise_std, args.accel_bias_std)):
        parser.error("IMU standard deviations must be finite and nonnegative")
    rotations = (False, True) if args.gates == "both" else (args.gates == "rotated",)
    passed = True
    for seed in range(args.seed, args.seed + args.runs):
        for rotated in rotations:
            summary = run(rotated, seed, args.output_dir, args.video, args.estimator,
                          scene=args.scene, imu_mode=args.imu, camera_every=args.camera_every,
                          camera_gap_seconds=args.camera_gap_seconds,
                          gyro_noise_std=args.gyro_noise_std, accel_noise_std=args.accel_noise_std,
                          accel_bias_std=args.accel_bias_std)
            print(json.dumps(summary), flush=True)
            passed &= summary["passed"]
    return 0 if passed else 1


if __name__ == "__main__":
    raise SystemExit(main())
