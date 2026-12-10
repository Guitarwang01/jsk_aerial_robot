#!/usr/bin/env python3
"""Position control for the right pectoral (0), left pectoral (1) and tail (2) fins."""

import math
import threading

import rospy
from sensor_msgs.msg import Joy
from spinal.msg import ServoControlCmd


class Teleop():
    def __init__(self):

        self.joy_dead_zone = rospy.get_param('~joy_dead_zone', 0.1)
        self.servo_center = 2048
        self.servo_range = rospy.get_param('~servo_range', 1024)
        self.auto_center_range = rospy.get_param('~auto_center_range', 512)
        self.auto_frequency = rospy.get_param('~auto_frequency', 1.5)
        self.auto_amplitude = rospy.get_param('~auto_amplitude', 512.0)
        self.auto_amplitude_rate = rospy.get_param('~auto_amplitude_rate', 64.0)
        self.auto_amplitude_step = rospy.get_param('~auto_amplitude_step', 64.0)

        if not (self.auto_center_range >= 0 and self.servo_range >= 0
                and self.auto_center_range + self.servo_range <= 4095 - self.servo_center):
            raise ValueError('Combined center offset and amplitude must fit the servo position range')
        if not math.isfinite(self.auto_frequency) or self.auto_frequency <= 0:
            raise ValueError('auto_frequency must be finite and positive')
        if not 0 <= self.joy_dead_zone < 1:
            raise ValueError('joy_dead_zone must be in [0, 1)')
        for value in (self.auto_amplitude, self.auto_amplitude_rate, self.auto_amplitude_step):
            if not math.isfinite(value) or value < 0:
                raise ValueError('Amplitude settings must be finite and nonnegative')
        self.auto_amplitude = min(self.auto_amplitude, self.servo_range)

        self.control_lock = threading.Lock()
        self.servo_axis = 0.0
        self.manual_mode = False
        self.amplitude_axis = 0.0
        self.amplitude_step_prev = 0.0
        self.auto_start_time = rospy.Time.now()
        self.amplitude_time = self.auto_start_time

        self.cmd_pub = rospy.Publisher('/servo/target_states', ServoControlCmd, queue_size=1)
        self.joy_sub = rospy.Subscriber('/joy', Joy, self._joyCallback)
        self.control_timer = rospy.Timer(rospy.Duration(0.02), self._controlLoop)

    def adjust_amplitude(self, delta):
        self.auto_amplitude = max(0.0, min(self.servo_range, self.auto_amplitude + delta))

    def update_amplitude(self, now):
        dt = max(0.0, (now - self.amplitude_time).to_sec())
        self.amplitude_time = now
        self.adjust_amplitude(self.amplitude_axis * self.auto_amplitude_rate * dt)

    def _joyCallback(self, msg):
        if len(msg.axes) < 3 or len(msg.buttons) < 6 or not math.isfinite(msg.axes[2]):
            return

        with self.control_lock:
            now = rospy.Time.now()
            self.update_amplitude(now)
            self.servo_axis = max(-1.0, min(1.0, msg.axes[2]))
            if abs(self.servo_axis) < self.joy_dead_zone:
                self.servo_axis = 0.0

            manual_mode = msg.buttons[5] == 1
            if self.manual_mode and not manual_mode:
                self.auto_start_time = now
            self.manual_mode = manual_mode

            # R2 increases amplitude and L2 decreases it.
            self.amplitude_axis = 0.0
            if len(msg.buttons) > 7 and len(msg.axes) > 4 and (msg.buttons[6] or msg.buttons[7]):
                axis = 0.5 * (msg.axes[3] - msg.axes[4])
                if math.isfinite(axis) and abs(axis) >= self.joy_dead_zone:
                    self.amplitude_axis = max(-1.0, min(1.0, axis))

            # Each D-pad press changes the amplitude once, including on Joy autorepeat.
            step = msg.axes[10] if len(msg.axes) > 10 else 0.0
            if step in (-1.0, 1.0) and step != self.amplitude_step_prev:
                self.adjust_amplitude(step * self.auto_amplitude_step)
            self.amplitude_step_prev = step

    def _controlLoop(self, event):
        with self.control_lock:
            now = rospy.Time.now()
            self.update_amplitude(now)
            if self.manual_mode:
                tail_target = self.servo_center - self.servo_axis * self.servo_range
            else:
                center_offset = -self.servo_axis * self.auto_center_range
                t = (now - self.auto_start_time).to_sec()
                swing = self.auto_amplitude * math.sin(2.0 * math.pi * self.auto_frequency * t)
                tail_target = self.servo_center + center_offset + swing

            servo_msg = ServoControlCmd()
            servo_msg.index = [0, 1, 2]
            servo_msg.cmd = [self.servo_center, self.servo_center, int(round(tail_target))]
            self.cmd_pub.publish(servo_msg)


if __name__ == "__main__":
    rospy.init_node("one_dof_fins")
    teleop_node = Teleop()
    rospy.spin()
