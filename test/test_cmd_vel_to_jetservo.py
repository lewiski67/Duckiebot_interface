#!/usr/bin/env python3

import os
import sys
import types
import unittest


class Vector:
    def __init__(self):
        self.x = 0.0
        self.y = 0.0
        self.z = 0.0


class Twist:
    def __init__(self):
        self.linear = Vector()
        self.angular = Vector()


class JetServo:
    def __init__(self):
        self.steering_servo = 0.0
        self.throttle = 0.0


sys.modules['rospy'] = types.ModuleType('rospy')
geometry_msgs = types.ModuleType('geometry_msgs')
geometry_msgs_msg = types.ModuleType('geometry_msgs.msg')
geometry_msgs_msg.Twist = Twist
geometry_msgs.msg = geometry_msgs_msg
sys.modules['geometry_msgs'] = geometry_msgs
sys.modules['geometry_msgs.msg'] = geometry_msgs_msg
vpa = types.ModuleType('vpa_robot_interface')
vpa_msg = types.ModuleType('vpa_robot_interface.msg')
vpa_msg.JetServo = JetServo
vpa.msg = vpa_msg
sys.modules['vpa_robot_interface'] = vpa
sys.modules['vpa_robot_interface.msg'] = vpa_msg

SCRIPT = os.path.abspath(os.path.join(
    os.path.dirname(__file__), '..', 'scripts', 'cmd_vel_to_jetservo.py'))
try:
    import importlib.util
    SPEC = importlib.util.spec_from_file_location('cmd_vel_to_jetservo', SCRIPT)
    MODULE = importlib.util.module_from_spec(SPEC)
    SPEC.loader.exec_module(MODULE)
except ImportError:
    import imp
    MODULE = imp.load_source('cmd_vel_to_jetservo', SCRIPT)


class CmdVelToJetServoTest(unittest.TestCase):
    def setUp(self):
        self.adapter = MODULE.CmdVelToJetServo.__new__(MODULE.CmdVelToJetServo)
        self.adapter.linear_scale = 1.0
        self.adapter.steering_gain = -1.0
        self.adapter.max_forward = 0.30
        self.adapter.max_reverse = 0.50

    def test_maps_ros_velocity_to_jetracer_controls(self):
        command = Twist()
        command.linear.x = 0.20
        command.angular.z = 0.75
        result = self.adapter.convert(command)
        self.assertAlmostEqual(0.20, result.throttle)
        self.assertAlmostEqual(-0.75, result.steering_servo)

    def test_clamps_actuator_ranges(self):
        command = Twist()
        command.linear.x = 1.0
        command.angular.z = -3.0
        result = self.adapter.convert(command)
        self.assertAlmostEqual(0.30, result.throttle)
        self.assertAlmostEqual(1.0, result.steering_servo)

    def test_zero_command_centers_and_stops(self):
        result = self.adapter.convert(Twist())
        self.assertEqual(0.0, result.throttle)
        self.assertEqual(0.0, result.steering_servo)


if __name__ == '__main__':
    unittest.main()
