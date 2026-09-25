#!/usr/bin/env python

import rospy

from geometry_msgs.msg import Twist
from vpa_robot_interface.msg import JetServo


class CmdVelToJetServo(object):
    def __init__(self):
        self.linear_scale = rospy.get_param('~linear_scale', 1.0)
        self.steering_gain = rospy.get_param('~steering_gain', -1.0)
        self.max_forward = rospy.get_param('~max_forward', 0.30)
        self.max_reverse = rospy.get_param('~max_reverse', 0.50)

        self.command_pub = rospy.Publisher('actuator_cmd', JetServo, queue_size=1)
        rospy.Subscriber('cmd_vel', Twist, self.cmd_vel_callback, queue_size=1)
        rospy.loginfo('cmd_vel to JetServo adapter ready')

    @staticmethod
    def clamp(value, lower, upper):
        return max(lower, min(upper, value))

    def convert(self, command):
        output = JetServo()
        output.throttle = self.clamp(
            command.linear.x * self.linear_scale,
            -self.max_reverse,
            self.max_forward)
        output.steering_servo = self.clamp(
            command.angular.z * self.steering_gain,
            -1.0,
            1.0)
        return output

    def cmd_vel_callback(self, command):
        self.command_pub.publish(self.convert(command))


if __name__ == '__main__':
    rospy.init_node('cmd_vel_to_jetservo')
    CmdVelToJetServo()
    rospy.spin()
