#!/usr/bin/env python3
"""Hardware-free checks for Jetson1's ROS actuator driver."""

import importlib.util
import os
import sys
import types
import unittest


class Bool(object):
    def __init__(self, data=False):
        self.data = data


class JetServo(object):
    def __init__(self, throttle=0.0, steering_servo=0.0):
        self.throttle = throttle
        self.steering_servo = steering_servo


class FakePWM(object):
    def __init__(self):
        self.commands = []
        self.frequency = None

    def setPWMFreq(self, frequency):
        self.frequency = frequency

    def setPWM(self, channel, start, end):
        self.commands.append((channel, start, end))


class FakeRospy(types.ModuleType):
    def __init__(self):
        super(FakeRospy, self).__init__('rospy')
        self.subscriptions = []

    def Subscriber(self, topic, message_type, callback, **kwargs):
        self.subscriptions.append((topic, callback))
        return callback

    def on_shutdown(self, callback):
        self.shutdown_callback = callback

    def loginfo(self, *args):
        pass

    def logwarn(self, *args):
        pass


rospy = FakeRospy()
sys.modules['rospy'] = rospy
std_msgs = types.ModuleType('std_msgs')
std_msgs.msg = types.ModuleType('std_msgs.msg')
std_msgs.msg.Bool = Bool
sys.modules['std_msgs'] = std_msgs
sys.modules['std_msgs.msg'] = std_msgs.msg
vpa = types.ModuleType('vpa_robot_interface')
vpa.msg = types.ModuleType('vpa_robot_interface.msg')
vpa.msg.JetServo = JetServo
sys.modules['vpa_robot_interface'] = vpa
sys.modules['vpa_robot_interface.msg'] = vpa.msg
driver = types.ModuleType('adafruits_driver')
driver.adafruit_servoe_kit = types.ModuleType('adafruits_driver.adafruit_servoe_kit')
driver.adafruit_servoe_kit.PWM = FakePWM
sys.modules['adafruits_driver'] = driver
sys.modules['adafruits_driver.adafruit_servoe_kit'] = driver.adafruit_servoe_kit

SCRIPT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..',
                                       'scripts', 'jet_base.py'))
SPEC = importlib.util.spec_from_file_location('jet_base', SCRIPT)
MODULE = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(MODULE)


class JetBaseTest(unittest.TestCase):
    def setUp(self):
        self.node = MODULE.JetRacerActuator()

    def test_starts_neutral_at_tested_frequency(self):
        self.assertEqual(60, self.node.pwm.frequency)
        self.assertEqual([(1, 0, 367), (0, 0, 400)],
                         self.node.pwm.commands[:2])
        self.assertTrue(self.node.local_brake)
        self.assertTrue(self.node.global_brake)

    def test_tested_forward_values_and_clamping(self):
        self.node.local_brk_cb(Bool(False))
        self.node.global_brk_cb(Bool(False))
        self.node.actuator_cb(JetServo(0.15, 0))
        self.assertEqual((1, 0, 389), self.node.pwm.commands[-2])
        self.node.actuator_cb(JetServo(1.0, 2.0))
        self.assertEqual((1, 0, MODULE.throttle_to_pwm(0.30)),
                         self.node.pwm.commands[-2])
        self.assertEqual((0, 0, 350), self.node.pwm.commands[-1])

    def test_reverse_interpolates_from_neutral(self):
        self.assertEqual(367, MODULE.throttle_to_pwm(0))
        self.assertEqual(352, MODULE.throttle_to_pwm(-0.10))
        self.assertEqual(MODULE.throttle_to_pwm(-0.50),
                         MODULE.throttle_to_pwm(-1.0))

    def test_brake_sets_idle_without_waiting_for_next_command(self):
        self.node.local_brk_cb(Bool(False))
        self.node.global_brk_cb(Bool(False))
        self.node.actuator_cb(JetServo(0.15, 0.5))
        self.node.global_brk_cb(Bool(True))
        self.assertEqual([(1, 0, 367), (0, 0, 400)],
                         self.node.pwm.commands[-2:])
        self.node.actuator_cb(JetServo(0.15, 0))
        self.assertEqual((1, 0, 367), self.node.pwm.commands[-2])

    def test_non_finite_command_and_shutdown_set_idle(self):
        self.node.local_brk_cb(Bool(False))
        self.node.global_brk_cb(Bool(False))
        self.node.actuator_cb(JetServo(0.15, 0))
        self.node.actuator_cb(JetServo(float('nan'), 0))
        self.assertEqual((1, 0, 367), self.node.pwm.commands[-2])
        self.node.actuator_cb(JetServo(0.15, 0))
        rospy.shutdown_callback()
        self.assertEqual((1, 0, 367), self.node.pwm.commands[-2])


if __name__ == '__main__':
    unittest.main()
