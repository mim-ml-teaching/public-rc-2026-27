"""Lab 9, Part 1. Design feedback at the upright equilibrium."""
import control
import numpy as np
from matplotlib import pyplot as plt

DAMPING = 0.5
dt = 0.01
times = np.arange(601) * dt
state = np.array([0.15, 0.0])  # angle from upright (rad), angular velocity (rad/s)

# TODO: enter your continuous-time Jacobians at upright.
# A = ...
# B = ...
Q = np.eye(2)
R = np.array([[1.0]])
# TODO: compute K once using control.lqr(A, B, Q, R).

angles, commands = [], []
for t in times:
    phi, omega = state
    u = 0.0  # TODO: replace the motor-off baseline with state feedback.
    angles.append(phi)
    commands.append(u)
    state += dt * np.array([omega, np.sin(phi) - DAMPING * omega + u])

fig, (angle_plot, command_plot) = plt.subplots(2, sharex=True)
angle_plot.plot(times, angles)
angle_plot.set_ylabel("Angle from upright (rad)")
command_plot.plot(times, commands)
command_plot.set(xlabel="Time (s)", ylabel="Normalized torque")
fig.tight_layout()
plt.show()
