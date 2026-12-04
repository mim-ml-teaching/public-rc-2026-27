# Homework 3 · Camera-based gate flight

Estimate gate or drone motion from the front camera and onboard sensors, then fly through every gate in course order. The sensors are unreliable. The IMU of the drone is noisy and biased, and the camera can have short outages at random intervals. You need to fuse the information from both sources, use a Kalman filter for state estimation and use the estimated state to control the drone. You need to implement the TODOs in these three files. You will also need to provide a report with your solution description. Submit a .zip file with all four files in it.

| File | What you provide |
| --- | --- |
| `vision.py` | `GateCamera.detect(frame)` returns a dictionary of gate observations keyed by gate ID. Each position points from the drone to the gate in drone body axes. |
| `estimation.py` | `GateEstimator.step(observations, dt, imu)` returns `(gate_estimates, drone_state)`. Choose what your Kalman filter estimates. An empty dictionary means no gate estimates are available, and `None` means no drone-state estimate is available. |
| `control.py` | `FlightController.step(gate_estimates, imu, dt, drone_state=None)` returns four nonnegative motor speeds in RPM, in order from `thrust1` to `thrust4`. Maintain `target` (current gate ID, starting at 0) and `finished` for the runner. |
| `report.pdf` | Describe how your solution works and why you chose it. We are also interested in the process of finding it. Describe what you tried that didn't work, what was hard, and how you came up with new versions. |

The structure of the problem is deliberately open (and the problem itself is pretty hard). You can choose to estimate any subset of the state space returned by the estimator. For example, you can return only the drone’s position or only the gates’ positions relative to the drone. That being said, you have to use a Kalman filter to make the estimations. In `control.py`, you will use those estimations to control the drone. We recommend using PID control (you can reuse your HW2 solution) for it, but it is not a requirement.

Choose a course with `--scene easy` (default, three gates along a line) or `--scene hard` (five gates on a quarter circle). Each seed shifts gate positions slightly around the selected layout. On the hard course, each gate faces the approach along the tangent to the nominal arc. On either course, `--gates straight` keeps the nominal headings, `--gates rotated` adds an independent yaw offset uniformly distributed between −15° and +15° to each heading, and `--gates both` runs both variants.

The controller receives the selected scene’s `gate_count`. Fly through gate IDs 0 to `gate_count - 1` in order. Both courses use the OpenCV ArUco dictionary `cv2.aruco.DICT_4X4_50`. In vision, use `self.calibration.tag_to_gate[tag_id]` to find which gate owns a detected ArUco tag. Viewed head-on from the approach side, OpenCV corners 0, 1, 2 and 3 are the tag’s top-left, top-right, bottom-right and bottom-left, respectively.

`interfaces.py` defines the shared data types, units and coordinate frames. The runner rotates gate observations into the initial level axes before estimation. The gates are stationary, and the estimator and controller receive IMU data.

During your testing, you can change `drone_control.py` for easier debugging, plotting, feedback and analysis. However, keep in mind that we will run your three files with the original `drone_control.py`, so make sure that they work with it.

## IMU noise and camera sampling

The IMU, estimator and controller run at 100 Hz. By default, the camera takes one image every 10 simulation steps (10 Hz). The IMU adds independent Gaussian noise to each axis before integration. The per-sample standard deviations are 0.005 rad/s for the gyro and 0.1 m/s² for the accelerometer. At startup, each accelerometer axis also draws a zero-mean Gaussian bias with standard deviation 0.05 m/s². That bias stays fixed for the flight.

For a sanity check, run the easy scene with unrotated gates and an ideal IMU. This disables both sample noise and bias while keeping the camera at 10 Hz. Rerun the same command without `--imu ideal` to compare on the same course.

```sh
uv run python drone_control.py --scene easy --gates straight --seed 0 --imu ideal
```

Use `--gyro-noise-std`, `--accel-noise-std` and `--accel-bias-std` to adjust the noisy IMU. The run seed reproduces the noise and bias, and the JSON summary records the sampled bias vector in `accel_bias_body_m_s2`.

The camera starts online. After a uniformly sampled 2–4 seconds online, it switches off for 0.5 seconds by default. After each outage, it draws a fresh 2–4-second online interval, so it always has at least two seconds to recover. The run seed reproduces the schedule independently of the IMU noise and course layout. Use `--camera-gap-seconds 0` to disable outages for a comparison, or supply another duration in seconds.

`--camera-every N` schedules a capture on steps 0, N, 2N and so on. An outage skips any capture due during that interval. On every step without a capture, `estimator.step` receives an empty observation dictionary, the current IMU estimate and the usual 0.01 s timestep. The controller still receives the estimator output every step.

`--video` records a single side-by-side MP4 at 100 frames per second. The left panel shows the live simulated view on every step. The right panel shows the image supplied to vision, holds it between captures, and goes black during outages until a fresh frame arrives. The JSON summary lists the outage intervals in simulation seconds under `camera_gaps`.

<video controls playsinline preload="metadata" width="800">
  <source src="assets/camera-comparison.mp4" type="video/mp4">
</video>

## Running the homework

From this directory, install the dependencies with Python 3.12 or 3.13:

```sh
uv sync --locked
uv run python drone_control.py --help
```

Record a flight on the curved course, or compare the estimators on the easy course.

```sh
uv run python drone_control.py --scene hard --gates straight --video
uv run python drone_control.py --gates straight --seed 0 --estimator naive
uv run python drone_control.py --gates straight --seed 0 --estimator kalman
```

The runner writes JSON summaries and requested videos to `outputs/`. Use `--seed` to repeat a particular course.

## AI Use

In your report, you should include how you used AI agents in the solution. We recommend that you implement most of the solution yourself. We may ask you about the code during the oral exam, and we may assess whether you understand both your solution at a higher level and your low-level coding choices.
