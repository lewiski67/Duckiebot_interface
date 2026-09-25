#!/usr/bin/python
"""ROS Melodic actuator driver for Jetson1's Waveshare JetRacer Pro."""

import math
import socket
import threading

import rospy
from std_msgs.msg import Bool
from vpa_robot_interface.msg import JetServo

from adafruits_driver.adafruit_servoe_kit import PWM


STEERING_LEFT_PWM = 450
STEERING_RIGHT_PWM = 350
STEERING_CENTER_PWM = 400
THROTTLE_FORWARD_PWM = 514
THROTTLE_STOPPED_PWM = 367
THROTTLE_REVERSE_PWM = 220
THROTTLE_CHN = 1
STEERING_CHN = 0
MAX_FORWARD_THROTTLE = 0.30
MAX_REVERSE_THROTTLE = 0.50


def _clamp(value, minimum, maximum):
    return max(minimum, min(maximum, value))


def throttle_to_pwm(throttle):
    """Map a bounded throttle to the tested 60 Hz ESC pulse range."""
    throttle = _clamp(throttle, -MAX_REVERSE_THROTTLE, MAX_FORWARD_THROTTLE)
    if throttle >= 0:
        return int(round(THROTTLE_STOPPED_PWM +
                         (THROTTLE_FORWARD_PWM - THROTTLE_STOPPED_PWM) * throttle))
    return int(round(THROTTLE_STOPPED_PWM +
                     (THROTTLE_STOPPED_PWM - THROTTLE_REVERSE_PWM) * throttle))


def steering_to_pwm(steering):
    steering = _clamp(steering, -1.0, 1.0)
    return int(round(STEERING_CENTER_PWM +
                     (STEERING_RIGHT_PWM - STEERING_LEFT_PWM) * steering / 2.0))


class JetRacerActuator(object):

    def __init__(self):
        self.robot_name = socket.gethostname()
        self.lock = threading.RLock()
        self.local_brake = True
        self.global_brake = True
        self.pwm = PWM()
        self.pwm.setPWMFreq(60)
        self.set_idle()  # Neutral before any subscriber can accept commands.
        rospy.on_shutdown(self.shut_hook)

        self.sub_cmd = rospy.Subscriber('actuator_cmd', JetServo,
                                        self.actuator_cb, queue_size=1)
        self.sub_local_brk = rospy.Subscriber('local_brake', Bool,
                                              self.local_brk_cb, queue_size=1)
        self.sub_global_brk = rospy.Subscriber('/global_brake', Bool,
                                               self.global_brk_cb, queue_size=1)
        rospy.loginfo('%s: traction node ready, brakes engaged', self.robot_name)

    def set_idle(self):
        with self.lock:
            self.pwm.setPWM(THROTTLE_CHN, 0, THROTTLE_STOPPED_PWM)
            self.pwm.setPWM(STEERING_CHN, 0, STEERING_CENTER_PWM)

    def local_brk_cb(self, msg):
        with self.lock:
            changed = self.local_brake != msg.data
            self.local_brake = msg.data
            if self.local_brake:
                self.set_idle()
            if changed:
                rospy.loginfo('%s: local brake status %s', self.robot_name,
                              self.local_brake)

    def global_brk_cb(self, msg):
        with self.lock:
            changed = self.global_brake != msg.data
            self.global_brake = msg.data
            if self.global_brake:
                self.set_idle()
            if changed:
                rospy.loginfo('%s: global brake status %s', self.robot_name,
                              self.global_brake)

    def actuator_cb(self, msg):
        with self.lock:
            if self.local_brake or self.global_brake:
                self.set_idle()
                return
            if any(math.isnan(value) or math.isinf(value)
                   for value in (msg.throttle, msg.steering_servo)):
                self.set_idle()
                rospy.logwarn('%s: invalid actuator command; setting idle',
                              self.robot_name)
                return
            self.pwm.setPWM(THROTTLE_CHN, 0, throttle_to_pwm(msg.throttle))
            self.pwm.setPWM(STEERING_CHN, 0, steering_to_pwm(msg.steering_servo))

    def shut_hook(self):
        self.set_idle()
        rospy.loginfo('%s: shutdown, reset actuators', self.robot_name)


if __name__ == '__main__':
    rospy.init_node('jetracer_traction')
    JetRacerActuator()
    rospy.spin()
