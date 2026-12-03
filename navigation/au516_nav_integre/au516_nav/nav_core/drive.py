"""Conversion between the navigation command (v, delta) and the robot command [speed, pulse].

Same conventions as the rest of the package and the Pico (Codes/main.py):
  * speed : motor setpoint in encoder pulses per 10 ms, limited to [-10, 50]
            (MotorDriverI2C.clamp on the Pico, SPEED_MIN / SPEED_MAX in serial_bridge.py);
  * pulse : servo pulse in microseconds, 1000 = 26.4 deg to the left, 1500 = straight,
            2000 = 21.4 deg to the right (measured, odometry_node.py: maxleft_steering_deg,
            maxright_steering_deg, steering_sign = -1). Each side is linear on its own.
  * delta : steering angle in rad, positive to the left (ROS convention).

odometry_node.py turns a pulse back into a steering angle with the same formula as
pulse_to_steer(), so what the navigation asks is what the odometry integrates.
The steering backlash is compensated afterwards by serial_bridge (steering_backlash_us).
"""

from dataclasses import dataclass
import math

from .control import clamp


@dataclass
class DriveCalibration:
    wheel_diameter: float = 0.068  # m (odometry_node.py)
    ticks_per_rev: float = 1260.0  # encoder ticks per wheel revolution
    max_steer_left: float = math.radians(26.4)  # rad, reached at servo_min (odometry_node.py)
    max_steer_right: float = math.radians(21.4)  # rad, reached at servo_max (odometry_node.py)
    servo_center: int = 1500  # us, wheels straight
    steering_sign: float = -1.0  # a pulse above 1500 turns to the right (negative angle)
    servo_min: int = 1000
    servo_max: int = 2000
    speed_min: int = -10
    speed_max: int = 50

    @property
    def max_steer(self):
        """Steering reachable on both sides (rad): the limit given to the navigation."""
        return min(self.max_steer_left, self.max_steer_right)

    @property
    def meters_per_tick(self):
        return math.pi * self.wheel_diameter / self.ticks_per_rev

    @property
    def k_v(self):
        """m/s for one unit of speed (1 pulse per 10 ms = 100 pulses per s)."""
        return 100.0 * self.meters_per_tick

    def to_command(self, v, delta):
        """(v in m/s, delta in rad) -> (speed, pulse) integers ready for serial_bridge."""
        speed = int(round(clamp(v / self.k_v, self.speed_min, self.speed_max)))
        side = self.steering_sign * delta  # < 0: pulse below the center (left side)
        if side < 0:
            pulse = self.servo_center + side / self.max_steer_left * (
                self.servo_center - self.servo_min)
        else:
            pulse = self.servo_center + side / self.max_steer_right * (
                self.servo_max - self.servo_center)
        pulse = int(round(clamp(pulse, self.servo_min, self.servo_max)))
        return speed, pulse

    def speed_to_velocity(self, speed):
        """Motor setpoint -> forward speed in m/s (what the closed-loop driver produces)."""
        return clamp(speed, self.speed_min, self.speed_max) * self.k_v

    def pulse_to_steer(self, pulse):
        """Servo pulse -> steering angle in rad (same formula as odometry_node.py)."""
        offset = clamp(pulse, self.servo_min, self.servo_max) - self.servo_center
        if offset < 0:  # left
            angle = offset / (self.servo_center - self.servo_min) * self.max_steer_left
        else:  # right
            angle = offset / (self.servo_max - self.servo_center) * self.max_steer_right
        return self.steering_sign * angle
