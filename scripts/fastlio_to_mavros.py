#!/usr/bin/env python3
"""Forward gravity-aligned FAST-LIO poses to MAVROS, at their real sample rate.

The position is the MID360 IMU origin. Set PX4 EKF2_EV_POS_X/Y/Z for its
lever arm; no position offset is also applied here. Output uses ROS FLU/ENU
conventions. MAVROS performs the FLU/ENU to FRD/NED conversions.
"""

import math
import threading
import time

import numpy as np
import rospy
from geometry_msgs.msg import PoseWithCovarianceStamped, Vector3Stamped
from nav_msgs.msg import Odometry
from tf.transformations import (quaternion_conjugate, quaternion_from_euler,
                                quaternion_matrix, quaternion_multiply)


def vector3(values, name, positive=False):
    out = np.asarray(values, dtype=float)
    if out.shape != (3,) or not np.isfinite(out).all():
        raise ValueError(name + ' must contain three finite numbers')
    if positive and (out <= 0).any():
        raise ValueError(name + ' values must be positive')
    return out


def unit_quaternion(values):
    q = np.asarray(values, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError('orientation must contain four finite numbers')
    norm = np.linalg.norm(q)
    if not math.isfinite(norm) or norm < 1e-8:
        raise ValueError('zero-length orientation quaternion')
    return q / norm


def gravity_alignment(gravity, yaw_deg=0.0):
    """Return q_world_source mapping source gravity onto world negative Z."""
    g = vector3(gravity, 'gravity')
    norm = np.linalg.norm(g)
    if not math.isfinite(norm) or norm < 1.0 or not math.isfinite(yaw_deg):
        raise ValueError('invalid gravity or world_yaw_deg')
    source_up = -g / norm
    world_up = np.array([0., 0., 1.])
    dot = float(np.clip(np.dot(source_up, world_up), -1., 1.))
    if dot < -1. + 1e-8:
        tilt = np.array([1., 0., 0., 0.])
    else:
        tilt = unit_quaternion(np.r_[np.cross(source_up, world_up), 1. + dot])
    yaw = quaternion_from_euler(0., 0., math.radians(yaw_deg))
    return unit_quaternion(quaternion_multiply(yaw, tilt))


def transform_pose(position, orientation, world_source, imu_in_body, origin):
    """Keep the IMU position, express orientation as the airframe FLU body."""
    rotation = quaternion_matrix(world_source)[:3, :3]
    p = rotation.dot(vector3(position, 'position') - vector3(origin, 'origin'))
    if not np.isfinite(p).all():
        raise ValueError('non-finite transformed position')
    q = quaternion_multiply(world_source, unit_quaternion(orientation))
    q = quaternion_multiply(q, quaternion_conjugate(imu_in_body))
    return p, unit_quaternion(q)


class FastlioToMavros:
    def __init__(self):
        self.input_frame = rospy.get_param('~input_frame', 'camera_init')
        self.child_frame = rospy.get_param('~input_child_frame', 'body')
        self.output_frame = rospy.get_param('~output_frame', 'odom')
        self.yaw_deg = float(rospy.get_param('~world_yaw_deg', 0.0))
        self.zero_origin = bool(rospy.get_param('~zero_position_at_start', True))
        self.max_delay = float(rospy.get_param('~max_delay_s', 0.5))
        self.future_tolerance = float(rospy.get_param('~future_tolerance_s', 0.05))
        if (not np.isfinite([self.yaw_deg, self.max_delay, self.future_tolerance]).all()
                or self.max_delay <= 0 or self.future_tolerance < 0):
            raise ValueError('invalid heading or timestamp limits')
        rpy = np.radians(vector3(rospy.get_param('~imu_in_body_rpy_deg', [0., 0., 0.]),
                                 'imu_in_body_rpy_deg'))
        self.imu_in_body = quaternion_from_euler(*rpy)
        pos_std = vector3(rospy.get_param('~position_stddev_m', [.2, .2, .2]),
                          'position_stddev_m', positive=True)
        angle_std = np.radians(vector3(
            rospy.get_param('~attitude_stddev_deg', [5., 5., 5.]),
            'attitude_stddev_deg', positive=True))
        self.covariance = np.diag(np.r_[pos_std ** 2, angle_std ** 2]).ravel().tolist()
        self.lock = threading.RLock()
        self.world_source = None
        self.origin = None
        self.last_stamp = None
        self.failed = False
        self.last_receive_wall = None
        self.count = 0
        self.rate_start = time.monotonic()
        output = rospy.get_param('~output_topic', '/mavros/vision_pose/pose_cov')
        self.publisher = rospy.Publisher(output, PoseWithCovarianceStamped,
                                         queue_size=1, latch=False)
        self.gravity_sub = rospy.Subscriber(
            rospy.get_param('~gravity_topic', '/fast_lio/gravity'), Vector3Stamped,
            self.gravity_cb, queue_size=1, tcp_nodelay=True)
        self.odom_sub = rospy.Subscriber(rospy.get_param('~odom_topic', '/Odometry'),
                                        Odometry, self.odom_cb, queue_size=1,
                                        tcp_nodelay=True)
        self.timer = rospy.Timer(rospy.Duration(.25), self.check_timeout)
        rospy.loginfo('Waiting for fresh FAST-LIO gravity and odometry; output: %s', output)

    def fresh(self, stamp):
        age = (rospy.Time.now() - stamp).to_sec()
        return stamp.to_sec() > 0 and -self.future_tolerance <= age <= self.max_delay

    def gravity_cb(self, message):
        with self.lock:
            if self.world_source is not None or self.failed:
                return
            if message.header.frame_id != self.input_frame or not self.fresh(message.header.stamp):
                rospy.logwarn_throttle(5., 'Waiting for fresh gravity in %s', self.input_frame)
                return
            try:
                self.world_source = gravity_alignment(
                    [message.vector.x, message.vector.y, message.vector.z], self.yaw_deg)
            except ValueError as error:
                rospy.logwarn_throttle(5., 'Rejecting gravity: %s', error)
                return
            rospy.loginfo('Gravity alignment fixed for this bridge session.')

    def odom_cb(self, message):
        with self.lock:
            if self.failed:
                return
            if (message.header.frame_id != self.input_frame
                    or message.child_frame_id != self.child_frame):
                rospy.logwarn_throttle(5., 'Dropping odometry with unexpected frame IDs')
                return
            if not self.fresh(message.header.stamp):
                rospy.logwarn_throttle(5., 'Dropping stale/future odometry; check time synchronization')
                return
            if self.world_source is None:
                rospy.logwarn_throttle(5., 'Waiting for /fast_lio/gravity from updated FAST-LIO')
                return
            if self.last_stamp is not None:
                delta = (message.header.stamp - self.last_stamp).to_sec()
                if delta < 0:
                    self.failed = True
                    rospy.logerr('Input time moved backwards. Restart FAST-LIO and the bridge together.')
                    return
                if delta == 0:
                    return
            pose = message.pose.pose
            try:
                p = vector3([pose.position.x, pose.position.y, pose.position.z], 'position')
                q = unit_quaternion([pose.orientation.x, pose.orientation.y,
                                     pose.orientation.z, pose.orientation.w])
                origin = (p.copy() if self.zero_origin else np.zeros(3)) if self.origin is None else self.origin
                position, orientation = transform_pose(
                    p, q, self.world_source, self.imu_in_body, origin)
            except ValueError as error:
                rospy.logwarn_throttle(5., 'Dropping invalid odometry: %s', error)
                return
            self.origin = origin
            output = PoseWithCovarianceStamped()
            output.header.stamp = message.header.stamp
            output.header.frame_id = self.output_frame
            output.pose.pose.position.x, output.pose.pose.position.y, output.pose.pose.position.z = position
            (output.pose.pose.orientation.x, output.pose.pose.orientation.y,
             output.pose.pose.orientation.z, output.pose.pose.orientation.w) = orientation
            output.pose.covariance = self.covariance
            self.publisher.publish(output)
            self.last_stamp = message.header.stamp
            self.last_receive_wall = time.monotonic()
            self.count += 1
            elapsed = self.last_receive_wall - self.rate_start
            if elapsed >= 10.:
                rospy.loginfo('Forwarding %.1f Hz at source measurement timestamps.', self.count / elapsed)
                self.count = 0
                self.rate_start = self.last_receive_wall

    def check_timeout(self, _event):
        with self.lock:
            if self.last_receive_wall is not None and time.monotonic() - self.last_receive_wall > self.max_delay:
                rospy.logwarn_throttle(5., 'FAST-LIO poses unavailable; no stale poses will be resent.')


if __name__ == '__main__':
    rospy.init_node('fastlio_to_mavros')
    try:
        bridge = FastlioToMavros()
        rospy.spin()
    except (ValueError, rospy.ROSInterruptException) as error:
        if not rospy.is_shutdown():
            rospy.logfatal('Bridge configuration error: %s', error)
            raise SystemExit(1)
