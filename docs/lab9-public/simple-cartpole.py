"""
Classic cart-pole system implemented by Rich Sutton et al.
Derived from http://incompleteideas.net/sutton/book/code/pole.c
"""
__copyright__ = "Copyright 2020, Microsoft Corp."


import argparse
import math
import random
from typing import Any

import control
import cv2
import imageio
import numpy as np

# Constants
GRAVITY = 9.8  # a classic...
CART_MASS = 0.31  # kg
POLE_MASS = 0.055  # kg
TOTAL_MASS = CART_MASS + POLE_MASS
POLE_HALF_LENGTH = 0.4 / 2  # half the pole's length in m
POLE_MASS_LENGTH = POLE_MASS * POLE_HALF_LENGTH
FORCE_MAG = 1.0
STEP_DURATION = 0.02  # seconds between state updates (20ms)
TRACK_WIDTH = 1.0  # m
FORCE_NOISE = 0.0  # additive force noise amplitude (N)
INITIAL_CART_POSITION = 0.0
INITIAL_POLE_ANGLE = math.pi + math.radians(2)


# Model parameters
class CartPoleModel:
    def __init__(self, initial_cart_position: float = 0, initial_pole_angle: float = math.pi):
        # cart position (m)
        self._cart_position = initial_cart_position

        # cart velocity (m/s)
        self._cart_velocity = 0

        # physical pole angle (rad), measured from hanging down
        self._pole_angle = initial_pole_angle

        # pole angular velocity (rad/s)
        self._pole_angular_velocity = 0

        # pole position (m)
        self._pole_center_position = initial_cart_position + math.sin(initial_pole_angle - math.pi) * POLE_HALF_LENGTH

        # pole velocity (m/s)
        self._pole_center_velocity = 0

    def step(self, command: float):
        # command is dimensionless. Optional additive noise is measured in newtons.
        force = FORCE_MAG * command + random.uniform(-FORCE_NOISE, FORCE_NOISE)

        phi = self._pole_angle - math.pi
        cos_phi = math.cos(phi)
        sin_phi = math.sin(phi)

        temp = (
            force + POLE_MASS_LENGTH * self._pole_angular_velocity**2 * sin_phi
        ) / TOTAL_MASS
        angularAccel = (GRAVITY * sin_phi - cos_phi * temp) / (
            POLE_HALF_LENGTH * (4.0 / 3.0 - (POLE_MASS * cos_phi**2) / TOTAL_MASS)
        )
        linearAccel = temp - (POLE_MASS_LENGTH * angularAccel * cos_phi) / TOTAL_MASS

        self._cart_position = self._cart_position + STEP_DURATION * self._cart_velocity
        self._cart_velocity = self._cart_velocity + STEP_DURATION * linearAccel

        self._pole_angle = (
            self._pole_angle + STEP_DURATION * self._pole_angular_velocity
        )
        self._pole_angular_velocity = (
            self._pole_angular_velocity + STEP_DURATION * angularAccel
        )

        # Use the pole center, not the cart center, for tracking
        # pole center velocity.
        self._pole_center_position = (
            self._cart_position + math.sin(self._pole_angle - math.pi) * POLE_HALF_LENGTH
        )
        self._pole_center_velocity = (
            self._cart_velocity
            + math.cos(self._pole_angle - math.pi) * self._pole_angular_velocity * POLE_HALF_LENGTH
        )

    def halted(self):
        # If the pole has fallen past 45 degrees, there's no use in continuing.
        return abs(self._pole_angle - math.pi) >= math.pi / 4

    def state(self):
        return {
            "cart_position": self._cart_position,
            "cart_velocity": self._cart_velocity,
            "pole_angle": self._pole_angle,
            "pole_angular_velocity": self._pole_angular_velocity,
            "pole_center_position": self._pole_center_position,
            "pole_center_velocity": self._pole_center_velocity,
        }


FRAMES = []


def visualize(state):
    global FRAMES
    width = 512
    image = np.zeros((208, width, 3), np.uint8)
    cart_x = int(state["cart_position"] * 50) + width // 2
    phi = state["pole_angle"] - math.pi
    pole_len = 100
    print(cart_x, phi)
    pole_x = int(math.sin(phi) * pole_len) + cart_x
    pole_y = -int(math.cos(phi) * pole_len) + 150
    cv2.line(image, (cart_x, 150), (pole_x, pole_y), (255, 255, 255), 3)
    cv2.circle(image, (cart_x, 150), 6, (255, 255, 255), -1)
    cv2.imshow("pole", image)
    FRAMES.append(image)
    cv2.waitKey(1)


def print_state(state, name):
    print(
        name,
        f'{state["cart_position"]:.4f}, {state["cart_velocity"]:.4f}, {state["pole_angle"]:.4f}, {state["pole_angular_velocity"]:.4f}',
    )


def linearize(): # TODO add parameters to this function if needed
    # TODO: implement this function
    A = np.array(
        [
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
            [0, 0, 0, 0],
        ]
    )
    B = np.array(
        [
            [0],
            [0],
            [0],
            [0],
        ]
    )
    return A, B


def no_force():
    pole = CartPoleModel(INITIAL_CART_POSITION, INITIAL_POLE_ANGLE)
    state = pole.state()
    for i in range(10000):
        if pole.halted():
            print("halted")
            break
        pole.step(0)
        state = pole.state()
        visualize(state)
        print_state(state, "current")


def controlled():
    pole = CartPoleModel(INITIAL_CART_POSITION, INITIAL_POLE_ANGLE)
    state = pole.state()
    A, B = linearize()
    Q = np.diag([0,0,0,0]) #TODO: fill in the matrix (vector)
    R = [0] # TODO: fill in the matrix (one value)
    K = control.lqr(A, B, Q, R)[0]
    print("K", K)
    for i in range(1300):
        force = -(
            K
            @ np.array(
                [
                    state["cart_position"],
                    state["cart_velocity"],
                    state["pole_angle"] - math.pi,
                    state["pole_angular_velocity"],
                ]
            )
        )[0]
        if force > 1:
            force = 1
        if force < -1:
            force = -1
        print("force", force)
        pole.step(force)
        state = pole.state()
        visualize(state)
        print_state(state, "current")
        if pole.halted():
            print("halted")
            break


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--no-force", action="store_true")
    ap.add_argument("--video-name", type=str)
    args = ap.parse_args()

    if args.no_force:
        no_force()
    else:
        controlled()
    if args.video_name:
        writer = imageio.get_writer(args.video_name, fps=20)
        for frame in FRAMES:
            writer.append_data(frame)
        writer.close()
