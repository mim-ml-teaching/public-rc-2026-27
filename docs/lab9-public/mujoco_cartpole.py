import time
from pathlib import Path

import mujoco
from mujoco import viewer
import numpy as np
import control
import imageio

VIEW = True
queue = []
renderer = None


def sim_reset(*, record=False):
    global model, data, viewer_window, renderer
    if "viewer_window" in globals():
        viewer_window.close()
    if renderer is not None:
        renderer.close()
    queue.clear()
    model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("mujoco_cartpole.xml")))
    renderer = mujoco.Renderer(model, height=480, width=640) if record else None
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    if VIEW:
        viewer_window = viewer.launch_passive(model, data)


def sim_step(forward):
    data.actuator("slide").ctrl = forward + np.random.choice([-1, 1]) * 0.001
    step_start = time.time()
    mujoco.mj_step(model, data)

    if renderer is not None:
        renderer.update_scene(data)
        frame = renderer.render()
        queue.append(frame)
    if VIEW:
        viewer_window.sync()

        time_until_next_step = model.opt.timestep - (time.time() - step_start)
        if time_until_next_step > 0:
            time.sleep(time_until_next_step)


def linearize(model):
    """Return continuous-time A and B at the centred upright equilibrium."""
    # TODO: enter the Jacobians you derived from the cart-pole equations.
    return np.zeros((4, 4)), np.zeros((4, 1))


def one_run():
    A, B = linearize(model)
    Q = np.diag([0, 0, 0, 0])  # TODO: choose the four state weights.
    R = np.zeros((1, 1))  # TODO: choose a positive motor weight.
    K = np.zeros((1, 4))  # Start with feedback off.
    # After implementing linearize() and choosing the weights, enable feedback:
    # K, _, _ = control.lqr(A, B, Q, R)
    print("K", K)

    for _ in range(400):
        angle = data.joint("hinge").qpos[0]
        angle_vel = data.joint("hinge").qvel[0]
        xpos = data.joint("slider").qpos[0]
        xvel = data.joint("slider").qvel[0]
        print("cart position", xpos, "pole angle", angle)
        state = np.array([xpos, xvel, angle - np.pi, angle_vel])
        sim_step(-(K @ state).item())


def save_video(queue, filename, fps):
    writer = imageio.get_writer(filename, fps=fps)
    for frame in queue:
        writer.append_data(frame)
    writer.close()


if __name__ == "__main__":
    sim_reset()
    one_run()
