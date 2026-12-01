"""First exercise: integrate the free pendulum and follow its point in phase space."""
import matplotlib.pyplot as plt
from matplotlib.widgets import Button, Slider
import numpy as np


DAMPING = 0.5


def angular_acceleration(theta, omega):
    return -np.sin(theta) - DAMPING * omega


def step(theta: float, omega: float, dt: float) -> tuple[float, float] | None:
    """Return the angle and angular velocity one timestep after (theta, omega)."""
    # TODO: use angular_acceleration() and your chosen numerical integration scheme.
    return None


def simulate(theta0, omega0, dt, duration=20.0):
    states = np.empty((round(duration / dt) + 1, 2))
    states[0] = theta0, omega0
    for i in range(len(states) - 1):
        next_state = step(*states[i], dt)
        if next_state is None:
            # The unfinished starter holds the chosen pose at rest throughout the run.
            states[:] = theta0, 0.0
            break
        states[i + 1] = next_state
    return states


def integration_view(dt=0.01):
    fig, (pendulum, phase) = plt.subplots(
        1, 2, figsize=(10, 5.5), num="Pendulum · numerical integration",
        gridspec_kw={"width_ratios": [1, 1.65]},
    )
    fig.subplots_adjust(bottom=0.28, wspace=0.3)
    pendulum.set(xlim=(-1.15, 1.15), ylim=(-1.15, 1.15), aspect="equal", title="Pendulum")
    pendulum.set_axis_off()
    pendulum.axvline(0, color="0.85", linestyle="--")
    rod, = pendulum.plot([], [], color="0.25", linewidth=2)
    pendulum.plot(0, 0, "o", color="0.25", markersize=5)
    bob, = pendulum.plot([], [], "o", color="tab:blue", markersize=14)
    clock = pendulum.text(0.02, 0.02, "", transform=pendulum.transAxes)

    phase.set(xlim=(-np.pi, 3 * np.pi), ylim=(-3, 3), xlabel="Angle θ (rad)",
              ylabel="Angular velocity ω (rad/s)", title="Phase space")
    phase.set_xticks(np.arange(-1, 4) * np.pi, ["−π", "0", "π", "2π", "3π"])
    theta, omega = np.meshgrid(np.linspace(-np.pi, 3 * np.pi, 25), np.linspace(-3, 3, 17))
    alpha = angular_acceleration(theta, omega)
    norm = np.maximum(np.hypot(omega, alpha), 1e-12)
    phase.quiver(theta, omega, omega / norm, alpha / norm, angles="xy",
                 scale_units="xy", scale=4, color="0.75", pivot="mid")
    trail, = phase.plot([], [], color="tab:blue")
    point, = phase.plot([], [], "o", color="tab:blue")

    angle = Slider(fig.add_axes([0.24, 0.13, 0.45, 0.04]), "Initial angle θ₀",
                   0, 2, valinit=1.05, valstep=0.01, valfmt="%.2fπ")
    speed = Slider(fig.add_axes([0.24, 0.06, 0.45, 0.04]), "Initial ω₀ (rad/s)",
                   -2, 2, valinit=0, valstep=0.1, valfmt="%.1f")
    for slider in (angle, speed):
        slider.vline.set_visible(False)
    release = Button(fig.add_axes([0.80, 0.065, 0.12, 0.085]), "Release")
    stride = max(1, round(0.04 / dt))
    timer = fig.canvas.new_timer(interval=round(1000 * stride * dt))
    states = simulate(np.pi * angle.val, speed.val, dt)
    frame = 0

    def draw():
        theta, omega = states[frame]
        lean = theta - np.pi
        x, y = np.sin(lean), np.cos(lean)
        rod.set_data([0, x], [0, y])
        bob.set_data([x], [y])
        trail.set_data(states[:frame + 1, 0], states[:frame + 1, 1])
        point.set_data([theta], [omega])
        clock.set_text(f"t = {frame * dt:.2f} s")
        fig.canvas.draw_idle()

    def reset(_):
        nonlocal states, frame
        timer.stop()
        states = simulate(np.pi * angle.val, speed.val, dt)
        frame = 0
        draw()

    def play(event):
        reset(event)
        timer.start()

    def advance():
        nonlocal frame
        frame = min(frame + stride, len(states) - 1)
        draw()
        if frame == len(states) - 1:
            timer.stop()

    angle.on_changed(reset)
    speed.on_changed(reset)
    release.on_clicked(play)
    timer.add_callback(advance)
    fig.canvas.mpl_connect("close_event", lambda event: timer.stop())
    draw()
    return fig, (angle, speed, release, timer)


if __name__ == "__main__":
    figure, controls = integration_view()
    plt.show()
