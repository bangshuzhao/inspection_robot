#!/usr/bin/env python3
import math
from collections import deque

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import Imu, LaserScan
from tf2_ros import Buffer, TransformBroadcaster, TransformListener


def planar(position, rotation):
    yaw = math.atan2(2 * (rotation.w * rotation.z + rotation.x * rotation.y),
                     1 - 2 * (rotation.y ** 2 + rotation.z ** 2))
    return np.array([position.x, position.y, yaw])


def rotate(xy, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    x, y = xy[..., 0], xy[..., 1]
    return np.stack((c * x - s * y, s * x + c * y), axis=-1)


def compose(a, b):
    return np.r_[a[:2] + rotate(b[:2], a[2]), a[2] + b[2]]


def inverse(pose):
    return np.r_[rotate(-pose[:2], -pose[2]), -pose[2]]


def search_grid(translation, angle, steps):
    offsets = np.arange(-steps, steps + 1)
    grid = np.stack(np.meshgrid(offsets, offsets, offsets), axis=-1).reshape(-1, 3)
    return grid * [translation, translation, math.radians(angle)]


class DriftCorrector(Node):
    def __init__(self):
        super().__init__('drift_corrector')
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.broadcaster = (TransformBroadcaster(self)
                            if self.declare_parameter('publish_tf', False).value else None)
        self.pose_pub = self.create_publisher(PoseStamped, '/drift_corrected_pose', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_corrected', 10)
        self.wheel_stamp = None
        self.gyro_bias = np.zeros(3)
        self.reset_bias_window()
        self.create_subscription(Odometry, '/wheel/odom', self.read_wheel, qos_profile_sensor_data)
        self.create_subscription(Imu, '/imu/data_raw', self.correct_imu, qos_profile_sensor_data)
        self.distance_map = None
        self.correction = None
        self.seed = None
        self.scans = deque(maxlen=10)
        self.coarse = search_grid(0.10, 3.0, 3)
        self.fine = search_grid(0.025, 0.75, 2)
        self.create_subscription(OccupancyGrid, '/map', self.set_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(PoseWithCovarianceStamped, '/initialpose', self.set_seed, 10)
        self.create_subscription(LaserScan, '/scan', self.scans.append, qos_profile_sensor_data)
        self.create_timer(0.02, self.update)

    def reset_bias_window(self):
        self.bias_start = None
        self.gyro_sum = np.zeros(3)
        self.gyro_count = 0

    def read_wheel(self, msg):
        twist = msg.twist.twist
        if twist.linear.x == twist.linear.y == twist.angular.z == 0.0:
            self.wheel_stamp = Time.from_msg(msg.header.stamp)
        else:
            self.wheel_stamp = None
            self.reset_bias_window()

    def correct_imu(self, msg):
        gyro = msg.angular_velocity
        sample = np.array([gyro.x, gyro.y, gyro.z])
        stamp = Time.from_msg(msg.header.stamp)
        stopped = (self.wheel_stamp is not None
                   and abs((stamp - self.wheel_stamp).nanoseconds) < 150_000_000)
        if stopped and np.linalg.norm(sample) < 0.01:
            if self.bias_start is None:
                self.bias_start = stamp
            self.gyro_sum += sample
            self.gyro_count += 1
            if (stamp - self.bias_start).nanoseconds >= 10_000_000_000:
                self.gyro_bias = self.gyro_sum / self.gyro_count
                self.reset_bias_window()
        else:
            self.reset_bias_window()
        gyro.x, gyro.y, gyro.z = map(float, sample - self.gyro_bias)
        self.imu_pub.publish(msg)

    def set_map(self, msg):
        self.map_frame = msg.header.frame_id
        self.map_origin = planar(msg.info.origin.position, msg.info.origin.orientation)
        grid = np.asarray(msg.data).reshape(msg.info.height, msg.info.width)
        distance = cv2.distanceTransform((grid < 65).astype(np.uint8), cv2.DIST_L2, 5)
        # Cap the contribution of dynamic objects and unobserved cells.
        self.distance_map = np.minimum(distance * msg.info.resolution, 0.45)
        self.distance_map[grid < 0] = 0.45
        self.resolution = msg.info.resolution

    def set_seed(self, msg):
        self.seed = msg

    def odom_pose(self, frame, stamp):
        transform = self.tf.lookup_transform('odom', frame, stamp).transform
        return planar(transform.translation, transform.rotation)

    def match(self, points, guess, candidates):
        world = rotate(points[None, :, :], candidates[:, None, 2]) + candidates[:, None, :2]
        cells = rotate(world - self.map_origin[:2], -self.map_origin[2]) / self.resolution - 0.5
        distances = cv2.remap(self.distance_map, cells[..., 0].astype(np.float32),
                              cells[..., 1].astype(np.float32), cv2.INTER_LINEAR,
                              borderMode=cv2.BORDER_CONSTANT, borderValue=0.45)
        cost = np.mean(distances ** 2, axis=1) + 0.12 * np.sum((candidates - guess) ** 2, axis=1)
        return candidates[np.argmin(cost)]

    def update(self):
        if self.distance_map is None or not self.scans:
            return
        scan = self.scans[0]
        stamp = Time.from_msg(scan.header.stamp)
        base, laser = 'base_footprint', scan.header.frame_id
        if not all(self.tf.can_transform('odom', frame, stamp) for frame in (base, laser)):
            return
        self.scans.popleft()
        odom_base = self.odom_pose(base, stamp)
        if self.seed is not None:
            seed_stamp = Time.from_msg(self.seed.header.stamp)
            seed_stamp = seed_stamp if seed_stamp.nanoseconds else stamp
            if not self.tf.can_transform('odom', base, seed_stamp):
                return
            pose = self.seed.pose.pose
            self.correction = compose(planar(pose.position, pose.orientation),
                                      inverse(self.odom_pose(base, seed_stamp)))
            self.seed = None
        elif self.correction is None:
            if not self.tf.can_transform(self.map_frame, 'odom', Time()):
                return
            transform = self.tf.lookup_transform(self.map_frame, 'odom', Time()).transform
            self.correction = planar(transform.translation, transform.rotation)

        laser_base = compose(inverse(odom_base), self.odom_pose(laser, stamp))
        ranges = np.asarray(scan.ranges)[::4]
        angles = scan.angle_min + 4 * scan.angle_increment * np.arange(len(ranges))
        valid = (ranges >= scan.range_min) & (ranges <= scan.range_max)
        if np.count_nonzero(valid) < 20:
            return
        points = rotate(np.c_[ranges[valid], np.zeros(np.count_nonzero(valid))],
                        angles[valid] + laser_base[2]) + laser_base[:2]
        guess = compose(self.correction, odom_base)
        coarse = self.match(points, guess, guess + self.coarse)
        pose = self.match(points, guess, coarse + self.fine)
        self.correction = compose(pose, inverse(odom_base))

        msg = PoseStamped()
        msg.header.frame_id, msg.header.stamp = self.map_frame, scan.header.stamp
        msg.pose.position.x, msg.pose.position.y = map(float, pose[:2])
        msg.pose.orientation.z = math.sin(pose[2] / 2)
        msg.pose.orientation.w = math.cos(pose[2] / 2)
        self.pose_pub.publish(msg)
        if self.broadcaster is not None:
            tf = TransformStamped()
            tf.header.frame_id = self.map_frame
            tf.header.stamp = (stamp + Duration(seconds=0.25)).to_msg()
            tf.child_frame_id = 'odom'
            tf.transform.translation.x, tf.transform.translation.y = map(float, self.correction[:2])
            tf.transform.rotation.z = math.sin(self.correction[2] / 2)
            tf.transform.rotation.w = math.cos(self.correction[2] / 2)
            self.broadcaster.sendTransform(tf)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(DriftCorrector())
