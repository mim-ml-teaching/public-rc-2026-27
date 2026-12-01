"""Explore the nonlinear pendulum near upright, first by hand and then with LQR."""
import argparse

import control
import matplotlib.pyplot as plt
from matplotlib.widgets import RadioButtons, Slider
import numpy as np


DT = 0.01
TIMES = np.arange(601) * DT
DAMPING = 0.5


def field(phi, omega, torque):
    return omega, np.sin(phi) - DAMPING * omega + torque


def trajectory(gain, initial_phi):
    states = np.empty((len(TIMES), 2))
    states[0] = [initial_phi, 0]
    for i, state in enumerate(states[:-1]):
        rate = field(*state, -gain @ state)
        states[i + 1] = state + DT * np.array(rate)
    return states


def phase_view():
    fig, axis = plt.subplots(figsize=(8, 6))
    fig.subplots_adjust(bottom=0.32)
    phi, omega = np.meshgrid(np.linspace(-1, 1, 17), np.linspace(-1, 1, 17))
    arrows = axis.quiver(np.pi + phi, omega, phi, omega, angles="xy", scale_units="xy",
                         scale=13, color="0.7", pivot="mid")
    path, = axis.plot([], [], color="tab:blue", label="Trajectory (6 s)")
    start, = axis.plot([], [], "o", color="tab:blue", label="Release from rest")
    axis.plot(np.pi, 0, "k+", markersize=12, label="Upright")
    axis.set(xlim=(np.pi - 1, np.pi + 1), ylim=(-1, 1), aspect="equal",
             xlabel="Pole angle θ (rad)", ylabel="Angular velocity ω (rad/s)",
             title="Direction of motion near upright")
    axis.set_xticks(np.pi + np.arange(-2, 3) * np.pi / 8,
                    ["3π/4", "7π/8", "π", "9π/8", "5π/4"])
    axis.legend(fontsize="small", loc="upper left")
    kp = Slider(fig.add_axes([0.24, 0.16, 0.6, 0.035]), "Angle gain", 0, 6, valinit=0)
    kv = Slider(fig.add_axes([0.24, 0.10, 0.6, 0.035]), "Velocity gain", 0, 4, valinit=0)
    lean = Slider(fig.add_axes([0.24, 0.04, 0.6, 0.035]), "Release θ (rad)", np.pi - 0.5, np.pi + 0.5,
                  valinit=np.pi + 0.15, valstep=np.pi + np.arange(-50, 51) / 100, valfmt="%.3f")

    def update(_):
        dx, dy = field(phi, omega, -kp.val * phi - kv.val * omega)
        norm = np.hypot(dx, dy)
        norm[norm == 0] = 1
        arrows.set_UVC(dx / norm, dy / norm)
        states = trajectory(np.array([kp.val, kv.val]), lean.val - np.pi)
        path.set_data(np.pi + states[:, 0], states[:, 1])
        start.set_data([lean.val], [0])
        fig.canvas.draw_idle()

    for slider in (kp, kv, lean):
        slider.vline.set_visible(False)
        slider.on_changed(update)
    update(None)
    return fig, (kp, kv, lean)


def cost_view():
    # A numerical linearization lets students check their own hand derivation.
    plant = control.nlsys(lambda t, x, u, params: np.array(field(*x, u[0])),
                          states=2, inputs=1)
    local = plant.linearize([0, 0], [0])
    cases = {"Baseline": (1, 1), "10 × R": (1, 10), "10 × Q and R": (10, 10)}
    fig, axes = plt.subplots(2, 2, figsize=(10, 7), sharex=True)
    fig.subplots_adjust(bottom=0.23, hspace=0.38, wspace=0.33)
    options = RadioButtons(fig.add_axes([0.09, 0.015, 0.27, 0.12]), list(cases))

    def update(label):
        q, r = cases[label]
        gain, _, _ = control.lqr(local.A, local.B, q * np.eye(2), [[r]])
        states = trajectory(gain[0], 0.15)
        torque = -(gain[0, 0] * states[:, 0] + gain[0, 1] * states[:, 1])
        state_rate = q * np.sum(states**2, axis=1)
        input_rate = r * torque**2
        for axis in axes.flat:
            axis.clear()
        angle, effort, rates, bill = axes.flat
        angle.plot(TIMES, states[:, 0])
        angle.set(ylabel="φ (rad)", title="Angle from upright")
        effort.plot(TIMES, torque)
        effort.set(ylabel="u (normalized)", title="Motor command")
        rates.plot(TIMES, state_rate, label="State")
        rates.plot(TIMES, input_rate, "--", label="Motor")
        rates.set(ylabel="Cost per second", title="How fast the meter ticks")
        rates.legend()
        total = np.r_[0, DT * np.cumsum((state_rate + input_rate)[:-1])]
        bill.plot(TIMES, total)
        bill.set(ylabel="Cost", title=f"Accumulated cost at 6 s = {total[-1]:.4f}")
        for axis in axes[1]:
            axis.set_xlabel("Time (s)")
        fig.canvas.draw_idle()

    options.on_clicked(update)
    update("Baseline")
    return fig, options


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("view", choices=["phase", "cost"])
    args = parser.parse_args()
    figure, widgets = phase_view() if args.view == "phase" else cost_view()
    plt.show()
