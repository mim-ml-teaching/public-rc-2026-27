"""Explore upright pendulum control with manual gains or LQR weights."""
from typing import Literal

import control
import matplotlib.pyplot as plt
from matplotlib.widgets import Slider
import numpy as np
import tyro


DT = 0.01
TIMES = np.arange(601) * DT
DAMPING = 0.5


def field(phi, omega, torque):
    return omega, np.sin(phi) - DAMPING * omega + torque


def motor_command(gain, phi, omega):
    return -gain[0] * phi - gain[1] * omega


def trajectory(gain, initial_phi):
    states = np.empty((len(TIMES), 2))
    states[0] = [initial_phi, 0]
    for i, (phi, omega) in enumerate(states[:-1]):
        rate = field(phi, omega, motor_command(gain, phi, omega))
        states[i + 1] = states[i] + DT * np.array(rate)
    return states


def elapsed_time_markers(phase, angle, effort):
    """Mark the same whole seconds on the phase portrait and both time traces."""
    seconds = np.arange(1, int(TIMES[-1]) + 1)
    indices = np.searchsorted(TIMES, seconds)
    colors = plt.get_cmap("viridis")(np.linspace(0.12, 0.72, len(seconds)))
    shapes = ("D", "s", "^", "v", "P", "o")
    markers = []
    for i, color in enumerate(colors):
        symbol = shapes[i % len(shapes)]
        markers.append([
            axis.plot([], [], linestyle="none", marker=symbol, color=color, markersize=6,
                      markeredgecolor="white", markeredgewidth=0.6)[0]
            for axis in (phase, angle, effort)
        ])

    # Keep the time key off the curve: several late samples can nearly coincide.
    phase.add_artist(phase.get_legend())
    phase.legend([group[0] for group in markers], [f"{s} s" for s in seconds],
                 loc="upper center", bbox_to_anchor=(0.5, -0.15), ncols=len(seconds),
                 fontsize="small", frameon=False, handlelength=0.8,
                 handletextpad=0.25, columnspacing=0.65, borderaxespad=0)

    def update(states, torque):
        for i, (phase_mark, angle_mark, effort_mark) in zip(indices, markers):
            lean, speed = states[i]
            phase_mark.set_data([np.pi + lean], [speed])
            angle_mark.set_data([TIMES[i]], [lean])
            effort_mark.set_data([TIMES[i]], [torque[i]])

    return update


def motion_plots(fig, grid, *, zoom_to_release=False, mark_seconds=False):
    """Set up the three motion plots shared by the manual and LQR exercises."""
    phase = fig.add_subplot(grid[:, 0])
    angle = fig.add_subplot(grid[0, 1])
    effort = fig.add_subplot(grid[1, 1], sharex=angle)

    samples = np.linspace(-1, 1, 11 if zoom_to_release else 17)
    grid_phi, grid_omega = np.meshgrid(samples, samples)
    phi, omega = grid_phi, grid_omega
    arrows = phase.quiver(np.pi + phi, omega, phi, omega, angles="xy", scale_units="xy",
                          scale=20 if zoom_to_release else 13,
                          color="0.55" if zoom_to_release else "0.7", pivot="mid")
    path, = phase.plot([], [], color="tab:blue", label="Trajectory (6 s)")
    start, = phase.plot([], [], "o", color="tab:blue", label="Release from rest")
    phase.plot(np.pi, 0, "k+", markersize=12, label="Upright")
    phase.set(xlim=(np.pi - 1, np.pi + 1), ylim=(-1, 1), aspect="equal",
              xlabel="Pole angle θ (rad)", ylabel="Angular velocity ω (rad/s)",
              title="Motion near upright")
    phase.set_xticks(np.pi + np.arange(-2, 3) * np.pi / 8,
                     ["3π/4", "7π/8", "π", "9π/8", "5π/4"])
    phase.legend(fontsize="small", loc="upper left")

    angle_trace, = angle.plot([], [], color="tab:blue")
    torque_trace, = effort.plot([], [], color="tab:orange")
    angle.set(xlim=(TIMES[0], TIMES[-1]), ylabel="Δθ (rad)", title="Angle from upright")
    effort.set(xlabel="Time (s)", ylabel="u", title="Normalised torque")

    update_markers = elapsed_time_markers(phase, angle, effort) if mark_seconds else None
    radius = 1.0

    def update(gain, release_theta):
        nonlocal radius, phi, omega
        initial_phi = release_theta - np.pi
        if zoom_to_release:
            # Keep the scale fixed across weights and leave room for the release point.
            span = max(0.2, 1.25 * abs(initial_phi))
            if span != radius:
                radius = span
                phi, omega = radius * grid_phi, radius * grid_omega
                arrows.set_offsets(np.column_stack(((np.pi + phi).ravel(), omega.ravel())))
                phase.set(xlim=(np.pi - radius, np.pi + radius), ylim=(-radius, radius))
                offsets = np.linspace(-radius, radius, 5)
                labels = ["π" if x == 0 else f"π{x:+.2f}" for x in offsets]
                phase.set_xticks(np.pi + offsets, labels)

        dx, dy = field(phi, omega, motor_command(gain, phi, omega))
        if zoom_to_release:
            # A common 1/20 s scale makes changes in acceleration visible at rest.
            arrows.set_UVC(dx, dy)
        else:
            norm = np.hypot(dx, dy)
            norm[norm == 0] = 1
            arrows.set_UVC(dx / norm, dy / norm)

        states = trajectory(gain, initial_phi)
        lean, speed = states.T
        torque = motor_command(gain, lean, speed)
        path.set_data(np.pi + lean, speed)
        start.set_data([release_theta], [0])
        angle_trace.set_data(TIMES, lean)
        torque_trace.set_data(TIMES, torque)
        if update_markers is not None:
            update_markers(states, torque)
        for axis in (angle, effort):
            axis.relim()
            axis.autoscale_view(scalex=False)
        return states, torque

    return update


def release_slider(fig):
    steps = np.pi + np.arange(-50, 51) / 100
    return Slider(fig.add_axes([0.24, 0.04, 0.56, 0.035]), "Release θ (rad)",
                  steps[0], steps[-1], valinit=np.pi + 0.15, valstep=steps, valfmt="%.3f")


def manual_view():
    fig = plt.figure(figsize=(10, 6), num="Pendulum · manual gains")
    grid = fig.add_gridspec(2, 2, width_ratios=[1.25, 1], left=0.09, right=0.96,
                            bottom=0.32, top=0.92, hspace=0.48, wspace=0.35)
    draw_motion = motion_plots(fig, grid)
    kp = Slider(fig.add_axes([0.24, 0.16, 0.56, 0.035]), "Angle gain", 0, 6, valinit=0)
    kv = Slider(fig.add_axes([0.24, 0.10, 0.56, 0.035]), "Velocity gain", 0, 4, valinit=0)
    release = release_slider(fig)

    def update(_):
        draw_motion([kp.val, kv.val], release.val)
        fig.canvas.draw_idle()

    for slider in (kp, kv, release):
        slider.vline.set_visible(False)
        slider.on_changed(update)
    update(None)
    return fig, (kp, kv, release)


def linearize():
    # TODO: replace the numerical Jacobians with the ones you derived at upright.
    plant = control.nlsys(lambda t, x, u, params: field(*x, u[0]), states=2, inputs=1)
    local = plant.linearize([0, 0], [0])
    return local.A, local.B


def lqr_view():
    A, B = linearize()
    fig = plt.figure(figsize=(12, 6), num="Pendulum · LQR weights")
    grid = fig.add_gridspec(2, 3, width_ratios=[1.35, 1, 1], left=0.07, right=0.98,
                            bottom=0.32, top=0.87, hspace=0.48, wspace=0.44)
    draw_motion = motion_plots(fig, grid, zoom_to_release=True, mark_seconds=True)
    rates = fig.add_subplot(grid[0, 2])
    bill = fig.add_subplot(grid[1, 2], sharex=rates)
    state_trace, = rates.plot([], [], color="tab:blue", label="State")
    input_trace, = rates.plot([], [], "--", color="tab:orange", label="Motor")
    total_trace, = bill.plot([], [])
    rates.set(xlim=(TIMES[0], TIMES[-1]), ylabel="Cost per second", title="Cost rate")
    rates.legend(fontsize="small")
    bill.set(xlabel="Time (s)", ylabel="Cost")
    gain_label = fig.suptitle("")

    q = Slider(fig.add_axes([0.24, 0.16, 0.56, 0.035]), "State weight q", 1, 10, valinit=1)
    r = Slider(fig.add_axes([0.24, 0.10, 0.56, 0.035]), "Motor weight r", 1, 10, valinit=1)
    release = release_slider(fig)

    def update(_):
        Q = q.val * np.eye(2)
        R = np.array([[r.val]])
        K, _, _ = control.lqr(A, B, Q, R)
        gain_label.set_text(f"LQR gains   kₚ = {K[0, 0]:.2f},   kᵥ = {K[0, 1]:.2f}")
        states, torque = draw_motion(K[0], release.val)

        state_rate = np.sum((states @ Q) * states, axis=1)
        input_rate = R.item() * torque**2
        total = np.r_[0, DT * np.cumsum((state_rate + input_rate)[:-1])]
        state_trace.set_data(TIMES, state_rate)
        input_trace.set_data(TIMES, input_rate)
        total_trace.set_data(TIMES, total)
        bill.set_title(f"Cost at 6 s = {total[-1]:.4f}")
        for axis in (rates, bill):
            axis.relim()
            axis.autoscale_view(scalex=False)
        fig.canvas.draw_idle()

    for slider in (q, r, release):
        slider.vline.set_visible(False)
        slider.on_changed(update)
    update(None)
    return fig, (q, r, release)


def main(mode: tyro.conf.Positional[Literal["manual", "lqr"]]) -> None:
    """Choose feedback gains manually or adjust the LQR cost weights."""
    figure, sliders = manual_view() if mode == "manual" else lqr_view()
    plt.show()


if __name__ == "__main__":
    tyro.cli(main)
