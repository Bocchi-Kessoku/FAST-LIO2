#!/usr/bin/env python3
"""ROS transport, timestamp and freshness checks on dedicated test topics."""
import time
import unittest

import numpy as np
import rospy
import rostest
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry


class BridgeWiringTest(unittest.TestCase):
    def wait_for(self, predicate, timeout=6.):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(.02)
        self.assertTrue(predicate(), 'ROS condition timed out')

    def test_transforms_timestamps_and_drops(self):
        received = []
        sink = rospy.Subscriber('/fastlio_bridge_test/pose_cov', PoseWithCovarianceStamped,
                                received.append, queue_size=20)
        source = rospy.Publisher('/fastlio_bridge_test/odom', Odometry, queue_size=1)
        gravity_pub = rospy.Publisher('/fastlio_bridge_test/gravity', Vector3Stamped,
                                     queue_size=1, latch=True)
        self.wait_for(lambda: source.get_num_connections() > 0
                      and gravity_pub.get_num_connections() > 0
                      and sink.get_num_connections() > 0)
        gravity = Vector3Stamped()
        gravity.header.frame_id = 'camera_init'
        gravity.header.stamp = rospy.Time.now()
        gravity.vector.z = -9.81
        gravity_pub.publish(gravity)
        rospy.sleep(.15)

        def send(x, stamp=None, frame='camera_init'):
            msg = Odometry()
            msg.header.frame_id = frame
            msg.child_frame_id = 'body'
            msg.header.stamp = stamp or rospy.Time.now()
            msg.pose.pose.position.x = x
            msg.pose.pose.position.y = 6.
            msg.pose.pose.position.z = 7.
            msg.pose.pose.orientation.w = 1.
            source.publish(msg)
            return msg.header.stamp

        first_stamp = send(5.)
        self.wait_for(lambda: len(received) == 1)
        first = received[0]
        self.assertEqual(first.header.stamp.to_nsec(), first_stamp.to_nsec())
        self.assertEqual(first.header.frame_id, 'odom')
        p = first.pose.pose.position
        np.testing.assert_allclose([p.x, p.y, p.z], [0., 0., 0.], atol=1e-9)
        second_stamp = send(6.)
        self.wait_for(lambda: len(received) == 2)
        second = received[1]
        p = second.pose.pose.position
        np.testing.assert_allclose([p.x, p.y, p.z], [0., 1., 0.], atol=1e-9)
        self.assertEqual(second.header.stamp.to_nsec(), second_stamp.to_nsec())
        q = second.pose.pose.orientation
        np.testing.assert_allclose([q.x, q.y, q.z, q.w],
                                   [0., 0., np.sqrt(.5), np.sqrt(.5)], atol=1e-9)
        covariance = np.asarray(second.pose.covariance).reshape(6, 6)
        np.testing.assert_allclose(np.diag(covariance)[:3], [.04, .04, .04])
        self.assertTrue((np.diag(covariance)[3:] > 0).all())

        send(6., stamp=second_stamp)  # duplicate source timestamp
        rospy.sleep(.06)
        send(6., frame='wrong_world')
        rospy.sleep(.06)
        send(6., stamp=rospy.Time.now() - rospy.Duration(2.))
        rospy.sleep(.06)
        send(float('nan'))
        rospy.sleep(.65)  # no timer may republish the last old pose
        self.assertEqual(len(received), 2)

        third_stamp = send(6., stamp=rospy.Time.now() - rospy.Duration(.02))
        self.wait_for(lambda: len(received) == 3)
        send(6., stamp=third_stamp - rospy.Duration(.01))
        rospy.sleep(.08)
        send(6.)  # backward input time latches a restart requirement
        rospy.sleep(.1)
        self.assertEqual(len(received), 3)


if __name__ == '__main__':
    rospy.init_node('test_bridge_wiring')
    rostest.rosrun('fast_lio', 'bridge_wiring', BridgeWiringTest)
