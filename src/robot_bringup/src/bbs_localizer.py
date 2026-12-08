#!/usr/bin/env python3
import heapq
from collections import Counter

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, TransformStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from scipy.ndimage import maximum_filter, maximum_filter1d
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformBroadcaster, TransformListener

from drift_corrector import compose, inverse, planar, rotate


def transform_points(points, pose):
    world = points.copy()
    world[:, :2] = rotate(points[:, :2], pose[2]) + pose[:2]
    return world


def scan_points(msg, tf):
    data = point_cloud2.read_points(msg, ('x', 'y', 'z'))
    points = np.column_stack([data[axis] for axis in 'xyz'])
    ranges = np.linalg.norm(points, axis=1)
    points = points[(ranges > 0.55) & (ranges < 12.0)]
    q, t = tf.rotation, tf.translation
    points = Rotation.from_quat([q.x, q.y, q.z, q.w]).apply(points) + [t.x, t.y, t.z]
    return points[(points[:, 2] > 0.25) & (points[:, 2] < 2.2)]


def downsample(points, size):
    _, indices = np.unique(np.floor(points / size).astype(np.int32), axis=0, return_index=True)
    return points[indices]


class VoxelMap:
    def __init__(self, points, size):
        self.size = size
        self.points = points
        self.tree = cKDTree(points)
        cells = np.floor(points / size).astype(np.int32)
        self.first = cells.min(axis=0)
        self.last = cells.max(axis=0)
        self.origin = self.first - [16, 16, 1]
        self.shape = self.last - self.origin + [2, 2, 2]
        grid = np.zeros(self.shape, dtype=np.uint8)
        grid[tuple((cells - self.origin).T)] = 1
        self.levels = [maximum_filter(grid, size=3, mode='constant')]
        # Each cell bounds all candidate translations in a 2^level square.
        for width in (2, 4, 8, 16):
            upper = maximum_filter1d(self.levels[0], width, axis=0, origin=-(width // 2), mode='constant')
            self.levels.append(maximum_filter1d(upper, width, axis=1, origin=-(width // 2), mode='constant'))

    def search(self, points):
        points = downsample(points, 0.30)
        points = points[np.linspace(0, len(points) - 1, min(450, len(points)), dtype=int)]
        angles = np.deg2rad(np.arange(-180, 180, 6))
        rotated = [np.floor(transform_points(points, [0, 0, yaw]) / self.size).astype(np.int32)
                   - self.origin for yaw in angles]
        candidates = []

        def queue(level, x, y, angle):
            ix, iy, iz = rotated[angle].T
            ix, iy = ix + x, iy + y
            inside = ((ix >= 0) & (ix < self.shape[0]) & (iy >= 0) & (iy < self.shape[1])
                      & (iz >= 0) & (iz < self.shape[2]))
            score = self.levels[level][ix[inside], iy[inside], iz[inside]].sum()
            heapq.heappush(candidates, (-int(score), level, x, y, angle))

        top = len(self.levels) - 1
        for angle in range(len(angles)):
            for x in range(self.first[0], self.last[0] + 1, 1 << top):
                for y in range(self.first[1], self.last[1] + 1, 1 << top):
                    queue(top, x, y, angle)
        while candidates:
            _, level, x, y, angle = heapq.heappop(candidates)
            if level == 0:
                return np.array([x * self.size, y * self.size, angles[angle]])
            step = 1 << (level - 1)
            for child_x in (x, x + step):
                for child_y in (y, y + step):
                    if child_x <= self.last[0] and child_y <= self.last[1]:
                        queue(level - 1, child_x, child_y, angle)

    def refine(self, points, pose):
        for _ in range(20):
            world = transform_points(points, pose)
            distances, indices = self.tree.query(world)
            inliers = distances < 0.25
            if np.count_nonzero(inliers) < max(35, 0.50 * len(points)):
                return None
            source = points[inliers, :2]
            target = self.points[indices[inliers], :2]
            a, b = source.mean(axis=0), target.mean(axis=0)
            u, v = source - a, target - b
            yaw = np.arctan2(np.sum(u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]), np.sum(u * v))
            new_pose = np.r_[b - rotate(a, yaw), yaw]
            delta = compose(inverse(pose), new_pose)
            pose = new_pose
            if np.linalg.norm(delta[:2]) < 0.002 and abs(np.sin(delta[2])) < 0.002:
                break
        return pose


class BBSLocalizer(Node):
    def __init__(self):
        super().__init__('bbs_localizer')
        self.map_file = self.declare_parameter('map_file', 'maps/110zbs_3d.npy').value
        self.build_map = self.declare_parameter('build_map', False).value
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.latest = self.correction = self.last_match = None
        self.create_subscription(PointCloud2, '/cx/lslidar_point_cloud', self.receive, qos_profile_sensor_data)
        self.create_timer(0.25, self.update)
        if self.build_map:
            self.hits = Counter()
            self.create_service(Trigger, '/bbs/save_map', self.save_map)
            return

        self.voxels = VoxelMap(np.load(self.map_file), self.declare_parameter('voxel_size', 0.15).value)
        self.pose_pub = self.create_publisher(PoseStamped, '/bbs/pose', 10)
        self.cloud_pub = self.create_publisher(PointCloud2, '/bbs/aligned_cloud', 1)
        self.map_pub = self.create_publisher(PointCloud2, '/bbs/map',
                                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_pub.publish(point_cloud2.create_cloud_xyz32(Header(frame_id='map'), self.voxels.points))
        if self.declare_parameter('publish_tf', False).value:
            self.broadcaster = TransformBroadcaster(self)
            self.create_timer(0.05, self.send_tf)

    def receive(self, msg):
        self.latest = msg

    def save_map(self, request, response):
        cells = np.array([cell for cell, count in self.hits.items() if count >= 2], dtype=np.float32)
        if not len(cells):
            response.message = 'Collect more scans before saving.'
            return response
        np.save(self.map_file, (cells + 0.5) * 0.08)
        response.success = True
        response.message = f'{self.map_file}: {len(cells)} voxels'
        return response

    def update(self):
        if self.latest is None:
            return
        msg = self.latest
        stamp = Time.from_msg(msg.header.stamp)
        frame = 'map' if self.build_map else 'odom'
        if not self.tf.can_transform(frame, 'base_footprint', stamp):
            return
        if not self.tf.can_transform('base_footprint', msg.header.frame_id, stamp):
            return
        self.latest = None
        base_tf = self.tf.lookup_transform(frame, 'base_footprint', stamp).transform
        laser_tf = self.tf.lookup_transform('base_footprint', msg.header.frame_id, stamp).transform
        base = planar(base_tf.translation, base_tf.rotation)
        points = scan_points(msg, laser_tf)
        if self.build_map:
            cells = np.unique(np.floor(transform_points(points, base) / 0.08).astype(np.int32), axis=0)
            self.hits.update(map(tuple, cells))
            return

        points = downsample(points, 0.18)
        if len(points) < 35:
            return
        globally = self.correction is None
        guess = self.voxels.search(points) if globally else compose(self.correction, base)
        pose = self.voxels.refine(points, guess)
        if pose is None:
            return
        self.correction = compose(pose, inverse(base))
        self.last_match = stamp
        if globally:
            self.get_logger().info(f'Global match: x={pose[0]:.2f} y={pose[1]:.2f} yaw={np.rad2deg(pose[2]):.1f}°')
        header = Header(frame_id='map', stamp=msg.header.stamp)
        output = PoseStamped(header=header)
        output.pose.position.x, output.pose.position.y = map(float, pose[:2])
        output.pose.orientation.z = float(np.sin(pose[2] / 2))
        output.pose.orientation.w = float(np.cos(pose[2] / 2))
        self.pose_pub.publish(output)
        self.cloud_pub.publish(point_cloud2.create_cloud_xyz32(header, transform_points(points, pose)))

    def send_tf(self):
        now = self.get_clock().now()
        if self.last_match is None or (now - self.last_match).nanoseconds > 1_000_000_000:
            return
        x, y, yaw = self.correction
        tf = TransformStamped(header=Header(frame_id='map', stamp=(now + Duration(seconds=0.15)).to_msg()),
                              child_frame_id='odom')
        tf.transform.translation.x, tf.transform.translation.y = float(x), float(y)
        tf.transform.rotation.z = float(np.sin(yaw / 2))
        tf.transform.rotation.w = float(np.cos(yaw / 2))
        self.broadcaster.sendTransform(tf)


if __name__ == '__main__':
    rclpy.init()
    rclpy.spin(BBSLocalizer())
