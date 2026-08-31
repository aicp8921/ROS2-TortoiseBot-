#!/usr/bi/env python3

import time
from math import pi

import RPi.GPIO as GPIO

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist


class TortoiseMotorDriver(Node):

    def __init__(self):
        super().__init__('tortoise_motor_driver')

        # ==========================================================
        # GPIO CONFIGURATION
        # Based exactly on the provided TortoiseBot wiring diagram
        # ==========================================================

        # LEFT MOTOR
        self.left_en = 13
        self.left_backward = 5
        self.left_forward = 6

        # RIGHT MOTOR
        self.right_en = 12
        self.right_forward = 16
        self.right_backward = 20

        # ==========================================================
        # ROBOT PARAMETERS
        # ==========================================================

        self.motor_rpm = 60.0

        self.wheel_diameter = 0.065       # meters
        self.wheel_separation = 0.166      # meters

        self.max_pwm = 100.0
        self.min_pwm = 15.0

        self.pwm_frequency = 100           # Hz

        # Maximum allowed robot linear velocity.
        self.max_linear_speed = 0.30       # m/s

        # Maximum allowed angular velocity.
        self.max_angular_speed = 1.50      # rad/s

        # Stop motors if /cmd_vel is not received.
        self.cmd_timeout = 0.50            # seconds

        # ==========================================================
        # MOTOR DIRECTION SETTINGS
        # ==========================================================
        #
        # Change these to True if one motor rotates opposite to
        # the desired robot direction.
        #
        self.left_inverted = False
        self.right_inverted = False

        # ==========================================================
        # CALCULATED PARAMETERS
        # ==========================================================

        self.wheel_radius = self.wheel_diameter / 2.0

        self.wheel_circumference = (
            2.0 * pi * self.wheel_radius
        )

        self.max_wheel_speed = (
            self.wheel_circumference *
            self.motor_rpm / 60.0
        )

        # ==========================================================
        # GPIO INITIALIZATION
        # ==========================================================

        GPIO.setmode(GPIO.BCM)
        GPIO.setwarnings(False)

        GPIO.setup(self.left_en, GPIO.OUT)
        GPIO.setup(self.left_forward, GPIO.OUT)
        GPIO.setup(self.left_backward, GPIO.OUT)

        GPIO.setup(self.right_en, GPIO.OUT)
        GPIO.setup(self.right_forward, GPIO.OUT)
        GPIO.setup(self.right_backward, GPIO.OUT)

        # PWM
        self.left_pwm = GPIO.PWM(
            self.left_en,
            self.pwm_frequency
        )

        self.right_pwm = GPIO.PWM(
            self.right_en,
            self.pwm_frequency
        )

        self.left_pwm.start(0)
        self.right_pwm.start(0)

        # Make sure robot starts stopped.
        self.stop_motors()

        # ==========================================================
        # ROS 2 SUBSCRIBER
        # ==========================================================

        self.cmd_vel_subscriber = self.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ==========================================================
        # WATCHDOG
        # ==========================================================

        self.last_cmd_time = time.monotonic()

        self.watchdog_timer = self.create_timer(
            0.1,
            self.watchdog_callback
        )

        # ==========================================================
        # INFORMATION
        # ==========================================================

        self.get_logger().info(
            '========================================'
        )

        self.get_logger().info(
            'TortoiseBot Motor Driver Started'
        )

        self.get_logger().info(
            f'Wheel diameter: {self.wheel_diameter:.3f} m'
        )

        self.get_logger().info(
            f'Wheel separation: {self.wheel_separation:.3f} m'
        )

        self.get_logger().info(
            f'Max wheel speed: {self.max_wheel_speed:.3f} m/s'
        )

        self.get_logger().info(
            'Waiting for /cmd_vel ...'
        )

        self.get_logger().info(
            '========================================'
        )

    # ==============================================================
    # /cmd_vel CALLBACK
    # ==============================================================

    def cmd_vel_callback(self, msg):

        # Record time of latest command.
        self.last_cmd_time = time.monotonic()

        # Robot velocity commands.
        linear_velocity = msg.linear.x
        angular_velocity = msg.angular.z

        # ----------------------------------------------------------
        # LIMIT COMMANDS
        # ----------------------------------------------------------

        linear_velocity = max(
            -self.max_linear_speed,
            min(
                self.max_linear_speed,
                linear_velocity
            )
        )

        angular_velocity = max(
            -self.max_angular_speed,
            min(
                self.max_angular_speed,
                angular_velocity
            )
        )

        # ----------------------------------------------------------
        # DIFFERENTIAL DRIVE EQUATIONS
        # ----------------------------------------------------------

        #
        #       vR = v + (w * L / 2)
        #       vL = v - (w * L / 2)
        #

        right_velocity = (
            linear_velocity
            + (
                angular_velocity *
                self.wheel_separation /
                2.0
            )
        )

        left_velocity = (
            linear_velocity
            - (
                angular_velocity *
                self.wheel_separation /
                2.0
            )
        )

        # ----------------------------------------------------------
        # LIMIT WHEEL SPEED
        # ----------------------------------------------------------

        right_velocity = max(
            -self.max_wheel_speed,
            min(
                self.max_wheel_speed,
                right_velocity
            )
        )

        left_velocity = max(
            -self.max_wheel_speed,
            min(
                self.max_wheel_speed,
                left_velocity
            )
        )

        # ----------------------------------------------------------
        # COMMAND MOTORS
        # ----------------------------------------------------------

        self.set_left_motor(left_velocity)
        self.set_right_motor(right_velocity)

    # ==============================================================
    # LEFT MOTOR
    # ==============================================================

    def set_left_motor(self, velocity):

        if self.left_inverted:
            velocity = -velocity

        if abs(velocity) < 0.001:
            self.stop_left_motor()
            return

        pwm_value = self.velocity_to_pwm(velocity)

        if velocity > 0:

            # LEFT FORWARD
            GPIO.output(
                self.left_forward,
                GPIO.HIGH
            )

            GPIO.output(
                self.left_backward,
                GPIO.LOW
            )

        else:

            # LEFT BACKWARD
            GPIO.output(
                self.left_forward,
                GPIO.LOW
            )

            GPIO.output(
                self.left_backward,
                GPIO.HIGH
            )

        self.left_pwm.ChangeDutyCycle(pwm_value)

    # ==============================================================
    # RIGHT MOTOR
    # ==============================================================

    def set_right_motor(self, velocity):

        if self.right_inverted:
            velocity = -velocity

        if abs(velocity) < 0.001:
            self.stop_right_motor()
            return

        pwm_value = self.velocity_to_pwm(velocity)

        if velocity > 0:

            # RIGHT FORWARD
            GPIO.output(
                self.right_forward,
                GPIO.HIGH
            )

            GPIO.output(
                self.right_backward,
                GPIO.LOW
            )

        else:

            # RIGHT BACKWARD
            GPIO.output(
                self.right_forward,
                GPIO.LOW
            )

            GPIO.output(
                self.right_backward,
                GPIO.HIGH
            )

        self.right_pwm.ChangeDutyCycle(pwm_value)

    # ==============================================================
    # VELOCITY → PWM
    # ==============================================================

    def velocity_to_pwm(self, velocity):

        speed = abs(velocity)

        if speed < 0.001:
            return 0

        # Convert wheel velocity to PWM percentage.

        pwm = (
            speed /
            self.max_wheel_speed
        ) * self.max_pwm

        pwm = max(
            self.min_pwm,
            min(
                self.max_pwm,
                pwm
            )
        )

        return pwm

    # ==============================================================
    # STOP LEFT
    # ==============================================================

    def stop_left_motor(self):

        self.left_pwm.ChangeDutyCycle(0)

        GPIO.output(
            self.left_forward,
            GPIO.LOW
        )

        GPIO.output(
            self.left_backward,
            GPIO.LOW
        )

    # ==============================================================
    # STOP RIGHT
    # ==============================================================

    def stop_right_motor(self):

        self.right_pwm.ChangeDutyCycle(0)

        GPIO.output(
            self.right_forward,
            GPIO.LOW
        )

        GPIO.output(
            self.right_backward,
            GPIO.LOW
        )

    # ==============================================================
    # STOP BOTH
    # ==============================================================

    def stop_motors(self):

        self.stop_left_motor()
        self.stop_right_motor()

    # ==============================================================
    # WATCHDOG
    # ==============================================================

    def watchdog_callback(self):

        elapsed = (
            time.monotonic() -
            self.last_cmd_time
        )

        if elapsed > self.cmd_timeout:

            self.stop_motors()

    # ==============================================================
    # CLEAN SHUTDOWN
    # ==============================================================

    def destroy_node(self):

        self.get_logger().info(
            'Stopping motors and cleaning GPIO...'
        )

        self.stop_motors()

        self.left_pwm.stop()
        self.right_pwm.stop()

        GPIO.cleanup()

        super().destroy_node()


# ==================================================================
# MAIN
# ==================================================================

def main(args=None):

    rclpy.init(args=args)

    node = TortoiseMotorDriver()

    try:

        rclpy.spin(node)

    except KeyboardInterrupt:

        pass

    finally:

        node.destroy_node()

        rclpy.shutdown()


if __name__ == '__main__':

    main()
