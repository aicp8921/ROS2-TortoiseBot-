#!/usr/bin/env python3

import sys
import tty
import termios
import select

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist


class SmoothTeleop(Node):

    def __init__(self):

        super().__init__("smooth_teleop")

        # -------------------------
        # Publisher
        # -------------------------

        self.publisher = self.create_publisher(
            Twist,
            "/cmd_vel",
            10
        )

        # Save terminal settings
        self.settings = termios.tcgetattr(sys.stdin)

        # -------------------------
        # Current Velocities
        # -------------------------

        self.current_linear = 0.0
        self.current_angular = 0.0

        # -------------------------
        # Target Velocities
        # -------------------------

        self.target_linear = 0.0
        self.target_angular = 0.0

        # -------------------------
        # Speed Limits
        # -------------------------

        self.max_linear_speed = 0.30
        self.max_angular_speed = 1.00

        # -------------------------
        # Acceleration
        # -------------------------

        self.linear_step = 0.02
        self.angular_step = 0.05

        # Publish at 20 Hz
        self.timer = self.create_timer(
            0.05,
            self.publish_velocity
        )

        self.get_logger().info("Teleop Started")


    # -------------------------------------------------
    # Read Keyboard
    # -------------------------------------------------

    def get_key(self):

        tty.setraw(sys.stdin.fileno())

        rlist, _, _ = select.select(
            [sys.stdin],
            [],
            [],
            0.05
        )

        if rlist:
            key = sys.stdin.read(1)
        else:
            key = ""

        termios.tcsetattr(
            sys.stdin,
            termios.TCSADRAIN,
            self.settings
        )

        return key


    # -------------------------------------------------
    # Keyboard Processing
    # -------------------------------------------------

    def keyboard_loop(self):

        key = self.get_key()

        if key == "i":

            self.target_linear = self.max_linear_speed
            self.target_angular = 0.0

        elif key == ",":

            self.target_linear = -self.max_linear_speed
            self.target_angular = 0.0

        elif key == "j":

            self.target_linear = 0.0
            self.target_angular = self.max_angular_speed

        elif key == "l":

            self.target_linear = 0.0
            self.target_angular = -self.max_angular_speed

        elif key == "u":

            self.target_linear = self.max_linear_speed
            self.target_angular = self.max_angular_speed

        elif key == "o":

            self.target_linear = self.max_linear_speed
            self.target_angular = -self.max_angular_speed

        elif key == "m":

            self.target_linear = -self.max_linear_speed
            self.target_angular = self.max_angular_speed

        elif key == ".":

            self.target_linear = -self.max_linear_speed
            self.target_angular = -self.max_angular_speed

        elif key == "k":

            self.target_linear = 0.0
            self.target_angular = 0.0

        # Increase speed
        elif key == "q":

            self.max_linear_speed += 0.05
            self.max_angular_speed += 0.10

            print(
                f"\nSpeed : {self.max_linear_speed:.2f} m/s"
            )

        # Decrease speed
        elif key == "z":

            self.max_linear_speed = max(
                0.05,
                self.max_linear_speed - 0.05
            )

            self.max_angular_speed = max(
                0.10,
                self.max_angular_speed - 0.10
            )

            print(
                f"\nSpeed : {self.max_linear_speed:.2f} m/s"
            )


    # -------------------------------------------------
    # Smooth Velocity Publisher
    # -------------------------------------------------

    def publish_velocity(self):

        # Linear

        if self.current_linear < self.target_linear:

            self.current_linear += self.linear_step

        elif self.current_linear > self.target_linear:

            self.current_linear -= self.linear_step

        # Angular

        if self.current_angular < self.target_angular:

            self.current_angular += self.angular_step

        elif self.current_angular > self.target_angular:

            self.current_angular -= self.angular_step

        # Prevent Overshoot

        if abs(self.current_linear - self.target_linear) < self.linear_step:

            self.current_linear = self.target_linear

        if abs(self.current_angular - self.target_angular) < self.angular_step:

            self.current_angular = self.target_angular

        # Publish Twist

        msg = Twist()

        msg.linear.x = self.current_linear
        msg.angular.z = self.current_angular

        self.publisher.publish(msg)


# -------------------------------------------------
# Main
# -------------------------------------------------

def main(args=None):

    rclpy.init(args=args)

    teleop = SmoothTeleop()

    try:

        while rclpy.ok():

            teleop.keyboard_loop()

            rclpy.spin_once(
                teleop,
                timeout_sec=0
            )

    except KeyboardInterrupt:

        pass

    finally:

        stop = Twist()

        teleop.publisher.publish(stop)

        teleop.destroy_node()

        rclpy.shutdown()


if __name__ == "__main__":
    main()
