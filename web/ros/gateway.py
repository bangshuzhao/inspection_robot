#!/usr/bin/env python3
import json
import math
import threading
import time
import uuid
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2
from std_srvs.srv import Empty, Trigger
from tf2_geometry_msgs import do_transform_pose
from yhs_can_interfaces.msg import CtrlCmd
from tf2_ros import Buffer, TransformException, TransformListener


def transform_points(points, transform):
    q, t = transform.rotation, transform.translation
    rotation = np.array([
        [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
        [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
        [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)],
    ])
    return points @ rotation.T + [t.x, t.y, t.z]


def grid_origin(pose):
    q = pose.orientation
    yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    return {'x': pose.position.x, 'y': pose.position.y, 'yaw': yaw}


def valid_grid(message):
    info = message.info
    return (info.width > 0 and info.height > 0 and math.isfinite(info.resolution)
            and info.resolution > 0 and len(message.data) == info.width * info.height)


class LifecycleProbe:
    """Polled under the gateway lock. Each manager has at most one outstanding request."""

    def __init__(self, node, manager):
        self.client = node.create_client(Trigger, f'/lifecycle_manager_{manager}/is_active')
        self.pending = None
        self.reset()

    def reset(self):
        if self.pending is not None:
            self.client.remove_pending_request(self.pending)
            self.pending = None
        self.sent_at = float('-inf')
        self.active_until = 0.0

    def available(self):
        try:
            if self.client.service_is_ready():
                return True
        except RuntimeError:  # RMW discovery failure is not evidence of an active manager.
            pass
        self.reset()
        return False

    def active(self):
        return self.available() and time.monotonic() < self.active_until

    def poll(self):
        if not self.available():
            return
        now = time.monotonic()
        if self.pending is not None:
            if now - self.sent_at >= 1.0 or self.pending.cancelled():
                self.client.remove_pending_request(self.pending)
                self.active_until = 0.0
            elif not self.pending.done():
                return
            else:
                response = self.pending.result() if self.pending.exception() is None else None
                # A delayed reply cannot extend readiness beyond the lease of the original request.
                self.active_until = self.sent_at + 2.0 if response and response.success else 0.0
            self.pending = None
        if now - self.sent_at >= 0.5:
            self.sent_at = now
            try:
                self.pending = self.client.call_async(Trigger.Request())
            except RuntimeError:
                self.active_until = 0.0


class RobotGateway(Node):
    def __init__(self):
        super().__init__('inspection_robot_web_gateway')
        self.lock = threading.RLock()
        self.stop_feedback = threading.Condition(self.lock)
        self.stop_after_ns = None
        self.last_stop_sample_ns = 0
        self.stationary_samples = 0
        self.zero_converted = False
        self.teleop_deadline = 0
        self.map_epoch = 0
        self.map_epoch_start_ns = 0
        self.map_stamp_ns = 0
        self.map_message = None
        self.map_version = 0
        self._clear_overlays()
        self.pose = None
        self.pose_stamp_ns = 0
        self.initial_pose_stamp_ns = 0
        self.last_cloud_received_at = 0
        self.odom_stamp_ns = 0
        self.scan_stamp_ns = 0
        self.navigation = None
        self.goal_handle = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                              reliability=ReliabilityPolicy.RELIABLE)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.local_costmap_sub = self.create_subscription(
            OccupancyGrid, '/local_costmap/costmap',
            lambda message: self.on_costmap('local', message), map_qos)
        self.global_costmap_sub = self.create_subscription(
            OccupancyGrid, '/global_costmap/costmap',
            lambda message: self.on_costmap('global', message), map_qos)
        self.slam_pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/pose', lambda msg: self.on_pose(msg, '/pose'), 10)
        self.pose_sub = self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', lambda msg: self.on_pose(msg, '/amcl_pose'), 10)
        self.odom_sub = self.create_subscription(Odometry, '/wheel/odom', self.on_odom, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/cx/lslidar_point_cloud', self.on_cloud, qos_profile_sensor_data)
        self.cloud_timer_group = MutuallyExclusiveCallbackGroup()
        self.cloud_timer = self.create_timer(0.05, self.project_pending_cloud,
                                             callback_group=self.cloud_timer_group)
        self.request_stationary_update = False
        self.nomotion = self.create_client(Empty, '/request_nomotion_update')
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.ctrl_sub = self.create_subscription(CtrlCmd, '/ctrl_cmd', self.on_converted_command, 1)
        self.teleop_timer = self.create_timer(0.1, self.expire_teleop)
        self.navigate = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.localization_manager = LifecycleProbe(self, 'localization')
        self.navigation_manager = LifecycleProbe(self, 'navigation')
        self.lifecycle_timer = self.create_timer(0.25, self.poll_lifecycle)

    def poll_lifecycle(self):
        with self.lock:
            self.localization_manager.poll()
            self.navigation_manager.poll()

    def _clear_overlays(self):
        self.costmap_messages = {name: deque(maxlen=4) for name in ('local', 'global')}
        self.pending_clouds = deque(maxlen=16)
        self.cloud = None
        self.cloud_stamp_ns = 0
        self.cloud_until = 0.0
        self.cloud_input_stamp_ns = 0
        self.cloud_input_until = 0.0

    def reset_map_layers(self):
        with self.lock:
            self.map_epoch_start_ns = self.get_clock().now().nanoseconds
            self.map_epoch += 1
            self.map_version += 1
            self.map_stamp_ns = 0
            self.map_message = None
            self._clear_overlays()
            self.tf.clear()  # Drop dynamic transforms from the previous map; static mounts persist.

    def _map_binding(self):
        return {'mapEpoch': self.map_epoch, 'mapVersion': self.map_version}

    def _layer_deadline(self, stamp_ns, max_age):
        # Both acquisition age and elapsed time since receipt limit the display lifetime.
        age = (self.get_clock().now().nanoseconds - stamp_ns) / 1e9
        if stamp_ns <= self.map_epoch_start_ns or age < -max_age:
            return None
        return time.monotonic() + max_age - max(age, 0.0)

    def on_map(self, message):
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        with self.lock:
            if stamp_ns <= self.map_epoch_start_ns or stamp_ns < self.map_stamp_ns:
                return
            self.map_stamp_ns = stamp_ns
            self.map_message = (message if message.header.frame_id.lstrip('/') == 'map'
                                and valid_grid(message) else None)
            self.map_version += 1
            self._clear_overlays()

    def on_costmap(self, name, message):
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        with self.lock:
            deadline = self._layer_deadline(stamp_ns, 1.5 if name == 'local' else 2.5)
            samples = self.costmap_messages[name]
            if (self.map_message is not None and deadline is not None
                    and (not samples or stamp_ns > samples[-1][0])):
                samples.append((stamp_ns, message, time.time(), deadline))

    def on_pose(self, message, source):
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        if message.header.frame_id.lstrip('/') != 'map':
            return
        pose = grid_origin(message.pose.pose)
        with self.lock:
            if (not self._fresh_stamp(stamp, self.get_clock().now().nanoseconds)
                    or stamp <= max(self.pose_stamp_ns, self.initial_pose_stamp_ns)
                    or not all(math.isfinite(v) for v in pose.values())):
                return
            self.pose_stamp_ns = stamp
            self.pose = {**pose, 'source': source, 'receivedAt': time.time(), 'mapEpoch': self.map_epoch}

    def _fresh_stamp(self, stamp, now_ns):
        return stamp > self.map_epoch_start_ns and 0 <= now_ns - stamp < 2_500_000_000

    def on_odom(self, message):
        self.observe_stop_feedback(message)
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        with self.lock:
            if self._fresh_stamp(stamp, self.get_clock().now().nanoseconds):
                self.odom_stamp_ns = max(self.odom_stamp_ns, stamp)

    def on_scan(self, message):
        if not message.header.frame_id or not len(message.ranges):
            return
        stamp = Time.from_msg(message.header.stamp).nanoseconds
        with self.lock:
            if self._fresh_stamp(stamp, self.get_clock().now().nanoseconds):
                self.scan_stamp_ns = max(self.scan_stamp_ns, stamp)
                # The first AMCL pose can be based on a scan acquired before /initialpose.
                # Request one new observation, not a second initialization or a motion command.
                if self.request_stationary_update and stamp > self.initial_pose_stamp_ns and self.nomotion.service_is_ready():
                    if self.pose_stamp_ns <= self.initial_pose_stamp_ns:
                        self.nomotion.call_async(Empty.Request())
                    self.request_stationary_update = False

    def on_cloud(self, message):
        received_at = time.time()
        until = time.monotonic() + 1.0
        stamp_ns = Time.from_msg(message.header.stamp).nanoseconds
        with self.lock:
            self.last_cloud_received_at = received_at
            now_ns = self.get_clock().now().nanoseconds
            if (self.map_message is None or not message.header.frame_id.lstrip('/')
                    or stamp_ns <= max(self.map_epoch_start_ns, self.cloud_input_stamp_ns)
                    or stamp_ns > now_ns):
                return
            self.cloud_input_stamp_ns = stamp_ns
            self.cloud_input_until = until
            if self._fresh_stamp(stamp_ns, now_ns):
                self.pending_clouds.append((stamp_ns, until, received_at, message))

    def project_pending_cloud(self):
        with self.lock:
            now, now_ns = time.monotonic(), self.get_clock().now().nanoseconds
            while self.pending_clouds:
                stamp_ns, until, _, _ = self.pending_clouds[0]
                if now < until and self._fresh_stamp(stamp_ns, now_ns):
                    break
                self.pending_clouds.popleft()
            if not self.pending_clouds:
                return
            candidates = tuple(reversed(self.pending_clouds))
            map_message = self.map_message
            binding = self._map_binding()

        # The latest lidar stamp often leads map TF. Use the newest frame with both exact transforms.
        for stamp_ns, until, received_at, message in candidates:
            stamp = Time.from_msg(message.header.stamp)
            source_frame = message.header.frame_id.lstrip('/')
            try:
                map_tf = self.tf.lookup_transform('map', source_frame, stamp).transform
                scan_tf = self.tf.lookup_transform('laser_scan', source_frame, stamp).transform
            except TransformException:
                continue
            break
        else:
            return

        data = point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)
        points = np.column_stack((data['x'], data['y'], data['z']))
        scan_points = transform_points(points, scan_tf)
        ranges = np.linalg.norm(scan_points[:, :2], axis=1)
        visible = ((scan_points[:, 2] >= -0.65) & (scan_points[:, 2] <= 0.15)
                   & (ranges >= 0.53) & (ranges <= 16.0))
        points = transform_points(points[visible], map_tf)
        points = points[::max(1, math.ceil(len(points) / 1200))]
        cloud = {
            **binding, 'ready': bool(len(points)), 'status': 'matched' if len(points) else 'empty_cloud',
            'frame': 'map', 'sourceFrame': source_frame,
            'pointCount': len(points), 'points': np.round(points[:, :2], 3).tolist(),
            'matchScore': self.map_match_score(points[:, :2], map_message),
            'receivedAt': received_at,
        }
        with self.lock:
            if self.map_version != binding['mapVersion']:
                return
            while self.pending_clouds and self.pending_clouds[0][0] <= stamp_ns:
                self.pending_clouds.popleft()
            if time.monotonic() < until and self._fresh_stamp(stamp_ns, self.get_clock().now().nanoseconds):
                self.cloud = cloud
                self.cloud_stamp_ns = stamp_ns
                self.cloud_until = until

    def _localization_ready(self, nodes, now_ns):
        # AMCL can accept /initialpose before the global costmap has its first map -> odom TF.
        return (self.map_message is not None and ('amcl', '/') in nodes
                and self._fresh_stamp(self.odom_stamp_ns, now_ns) and self._fresh_stamp(self.scan_stamp_ns, now_ns)
                and self.localization_manager.active())

    def state(self):
        with self.lock:
            message = self.map_message
            pose = self.pose
            nodes = set(self.get_node_names_and_namespaces())
            car_nodes = {('robot_state_publisher', '/'), ('lslidar_driver_node', '/cx'),
                         ('lidar_self_filter', '/cx'), ('cloud_to_scan', '/'),
                         ('yesense_pub', '/'), ('camera', '/camera'),
                         ('yhs_can_control_node', '/'), ('ekf_filter_node', '/'),
                         ('cmd_vel_converter', '/')}
            missing_nodes = sorted(name for name, namespace in car_nodes if (name, namespace) not in nodes)
            now_ns = self.get_clock().now().nanoseconds
            odom_ready = self._fresh_stamp(self.odom_stamp_ns, now_ns)
            scan_ready = self._fresh_stamp(self.scan_stamp_ns, now_ns)
            cloud_ready = 0 <= time.time() - self.last_cloud_received_at < 2.5
            car_ready = not missing_nodes and odom_ready and cloud_ready and scan_ready
            inputs_ready = message is not None and scan_ready and odom_ready
            tf_stamp = 0
            if inputs_ready:
                try:
                    tf = self.tf.lookup_transform('map', 'base_footprint', Time())
                    tf_stamp = Time.from_msg(tf.header.stamp).nanoseconds
                except TransformException:
                    pass
            # Both localizers can keep broadcasting TF without publishing another pose at rest.
            localized = inputs_ready and self._fresh_stamp(tf_stamp, now_ns)
            slam_ready = (localized and ('slam_toolbox', '/') in nodes
                          and pose is not None and pose['source'] == '/pose')
            localization_ready = self._localization_ready(nodes, now_ns)
            nav2_ready = (localization_ready and localized and self.navigation_manager.active()
                          and self.navigate.server_is_ready())
            amcl_ready = (localized and localization_ready and pose is not None
                          and pose['source'] == '/amcl_pose' and self.pose_stamp_ns >= self.map_stamp_ns)
            pose_ready = slam_ready or amcl_ready
            pose_confirmed = (amcl_ready
                              and tf_stamp >= self.initial_pose_stamp_ns >= self.map_stamp_ns > 0)
            result = {
                'rosOnline': True,
                'carReady': car_ready,
                'carDiagnostics': {
                    'missingNodes': missing_nodes,
                    'wheelOdomReady': odom_ready,
                    'scanReady': scan_ready,
                    'pointCloudReady': cloud_ready,
                },
                'slamReady': slam_ready,
                'mapReady': message is not None,
                **self._map_binding(),
                'poseReady': pose_ready,
                'poseConfirmed': pose_confirmed,
                'localizationReady': localization_ready,
                'nav2Ready': nav2_ready,
                'pose': pose if pose_ready else None,
                'navigation': self.navigation,
            }
            if message:
                result['mapMeta'] = {
                    'width': message.info.width,
                    'height': message.info.height,
                    'resolution': message.info.resolution,
                    'origin': {
                        'x': message.info.origin.position.x,
                        'y': message.info.origin.position.y,
                        'yaw': math.atan2(2 * message.info.origin.orientation.w * message.info.origin.orientation.z,
                                         1 - 2 * message.info.origin.orientation.z ** 2),
                    },
                }
            return result

    def map_data(self):
        with self.lock:
            message = self.map_message
            binding = self._map_binding()
            if message is None:
                return {**binding, 'ready': False, 'status': 'invalid_map' if self.map_stamp_ns else 'waiting_map'}
            return {
                **binding, 'ready': True, 'frame': 'map',
                'width': message.info.width,
                'height': message.info.height,
                'resolution': message.info.resolution,
                'origin': grid_origin(message.info.origin),
                'data': list(message.data),
            }

    def costmap_layer_data(self, sample, binding):
        layer = {**binding, 'ready': False, 'data': []}
        if sample is None:
            return {**layer, 'status': 'waiting'}
        _, message, received_at, deadline = sample
        source_frame = message.header.frame_id.lstrip('/')
        layer.update(sourceFrame=source_frame, receivedAt=received_at)
        if time.monotonic() >= deadline:
            return {**layer, 'status': 'stale'}
        if not source_frame or not valid_grid(message):
            return {**layer, 'status': 'invalid_grid'}
        origin = message.info.origin
        if source_frame != 'map':
            try:
                transform = self.tf.lookup_transform('map', source_frame, Time.from_msg(message.header.stamp))
            except TransformException:
                return {**layer, 'status': 'waiting_transform'}
            origin = do_transform_pose(origin, transform)
        return {
            **layer, 'ready': True, 'frame': 'map',
            'status': 'ready',
            'width': message.info.width,
            'height': message.info.height,
            'resolution': message.info.resolution,
            'origin': grid_origin(origin),
            'data': list(message.data),
        }

    def costmaps_data(self):
        with self.lock:
            binding = self._map_binding()
            samples = {name: list(reversed(frames)) for name, frames in self.costmap_messages.items()}
        layers = {}
        for name, frames in samples.items():
            layer = self.costmap_layer_data(frames[0] if frames else None, binding)
            if layer['status'] == 'waiting_transform':
                for frame in frames[1:]:
                    earlier = self.costmap_layer_data(frame, binding)
                    if earlier['ready']:
                        layer = earlier
                        break
            layers[name] = layer
        return {**binding, **layers}

    def cloud_data(self):
        with self.lock:
            now, now_ns = time.monotonic(), self.get_clock().now().nanoseconds
            if (self.cloud is not None and now < self.cloud_until
                    and self._fresh_stamp(self.cloud_stamp_ns, now_ns)):
                return dict(self.cloud)
            if self.map_message is None:
                status = 'waiting_map'
            elif not self.cloud_input_stamp_ns:
                status = 'waiting_cloud'
            elif now < self.cloud_input_until and self._fresh_stamp(self.cloud_input_stamp_ns, now_ns):
                status = 'waiting_transform'
            else:
                status = 'stale'
            return {**self._map_binding(), 'ready': False, 'status': status, 'frame': 'map',
                    'sourceFrame': '', 'pointCount': 0, 'points': [], 'matchScore': None, 'receivedAt': 0}

    def map_match_score(self, points, message):
        if message is None or not len(points):
            return None
        info = message.info
        origin = info.origin
        yaw = grid_origin(origin)['yaw']
        dx, dy = points[:, 0] - origin.position.x, points[:, 1] - origin.position.y
        col = np.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution).astype(int)
        row = np.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution).astype(int)
        grid = np.asarray(message.data).reshape(info.height, info.width)
        on_map = (row >= 0) & (row < info.height) & (col >= 0) & (col < info.width)
        matches = np.zeros(len(points), dtype=bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = row + dr, col + dc
                inside = on_map & (r >= 0) & (r < info.height) & (c >= 0) & (c < info.width)
                matches[inside] |= grid[r[inside], c[inside]] >= 50
        return float(matches.mean())

    def set_initial_pose(self, data):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.pose.pose.position.x = float(data['x'])
        message.pose.pose.position.y = float(data['y'])
        yaw = float(data.get('yaw', 0.0))
        message.pose.pose.orientation.z = math.sin(yaw / 2)
        message.pose.pose.orientation.w = math.cos(yaw / 2)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        with self.lock:
            stamp = self.get_clock().now()
            if not self._localization_ready(self.get_node_names_and_namespaces(), stamp.nanoseconds):
                raise ValueError('等待定位服务、当前地图和传感器就绪')
            message.header.stamp = stamp.to_msg()
            self.initial_pose_pub.publish(message)
            self.initial_pose_stamp_ns = stamp.nanoseconds
            self.request_stationary_update = True
            self.pose = None

    def reset_pose_confirmation(self):
        with self.lock:
            self.request_stationary_update = False
            self.reset_map_layers()
            self.localization_manager.reset()
            self.navigation_manager.reset()
            self.initial_pose_stamp_ns = self.pose_stamp_ns = 0
            self.odom_stamp_ns = self.scan_stamp_ns = 0
            self.pose = None

    def command_velocity(self, data):
        message = Twist()
        message.linear.x = float(data.get('linearX', 0))
        message.angular.z = float(data.get('angularZ', 0))
        moving = bool(message.linear.x or message.angular.z)
        with self.lock:
            if moving and self.stop_after_ns is not None:
                raise ValueError('正在确认停车')
            self.cmd_vel_pub.publish(message)
            self.teleop_deadline = time.monotonic() + 0.6 if moving else 0

    def expire_teleop(self):
        with self.lock:
            if self.teleop_deadline and time.monotonic() >= self.teleop_deadline:
                self.cmd_vel_pub.publish(Twist())
                self.teleop_deadline = 0

    def on_converted_command(self, message):
        with self.stop_feedback:
            if self.stop_after_ns is not None:
                self.zero_converted = message.ctrl_cmd_linear == 0 and message.ctrl_cmd_angular == 0
                self.stop_feedback.notify_all()

    def observe_stop_feedback(self, message):
        with self.stop_feedback:
            if self.stop_after_ns is None:
                return
            stamp = Time.from_msg(message.header.stamp).nanoseconds
            if stamp <= max(self.stop_after_ns, self.last_stop_sample_ns):
                return
            self.last_stop_sample_ns = stamp
            twist = message.twist.twist
            stationary = abs(twist.linear.x) <= 0.005 and abs(twist.angular.z) <= 0.01
            self.stationary_samples = self.stationary_samples + 1 if stationary else 0
            self.stop_feedback.notify_all()

    def stop_motion(self):
        with self.stop_feedback:
            self.teleop_deadline = 0
            self.stationary_samples = 0
            self.zero_converted = False
            self.stop_after_ns = self.get_clock().now().nanoseconds
            self.last_stop_sample_ns = self.stop_after_ns
            deadline = time.monotonic() + 3
            try:
                while time.monotonic() < deadline:
                    self.cmd_vel_pub.publish(Twist())
                    if self.stop_feedback.wait_for(
                            lambda: self.zero_converted and self.stationary_samples >= 3, 0.2):
                        return True
                return False
            finally:
                self.stop_after_ns = None

    def start_navigation(self, data):
        from unique_identifier_msgs.msg import UUID

        if not isinstance(data, dict) or ('id' in data and not isinstance(data['id'], str)):
            raise ValueError('无效导航任务标识')
        task_id = str(uuid.UUID(data['id'])) if 'id' in data else str(uuid.uuid4())
        points = data.get('points')
        if not isinstance(points, list) or not points:
            raise ValueError('路线至少需要一个点位')
        goal = NavigateThroughPoses.Goal()
        for point in points:
            if not isinstance(point, dict):
                raise ValueError('无效路线点位')
            x, y, yaw = point.get('x'), point.get('y'), point.get('yaw', 0.0)
            if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y, yaw)):
                raise ValueError('路线点位坐标和朝向必须为有限数值')
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            goal.poses.append(pose)

        with self.lock:
            if self.navigation and self.navigation['id'] == task_id:
                return dict(self.navigation)
            if self.navigation and self.navigation['status'] in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                raise NavigationError(409, '当前已有导航任务')
            state = self.state()
            if not state['nav2Ready']:
                raise NavigationError(503, 'Nav2 导航服务尚未就绪', not_submitted=True)
            if not state['carReady']:
                raise NavigationError(409, '整机驱动尚未就绪')
            if not state['poseReady'] or not state['poseConfirmed']:
                raise NavigationError(409, '等待初始位姿完成定位确认')
            self.navigation = {'id': task_id, 'status': 'SUBMITTED', 'distanceRemaining': None,
                               'cancelRequested': False}
            self.goal_handle = None
            self._next_result_check = time.monotonic() + 10
            try:
                future = self.navigate.send_goal_async(goal, goal_uuid=UUID(uuid=list(uuid.UUID(task_id).bytes)),
                    feedback_callback=lambda msg: self.on_feedback(task_id, msg))
                future.add_done_callback(lambda result: self.on_goal_response(task_id, result))
            except Exception as error:
                self.navigation.update(message=str(error), needsResultQuery=True)
                raise NavigationError(503, str(error)) from error
            return dict(self.navigation)

    def on_goal_response(self, task_id, future):
        with self.lock:
            task = self.navigation
            active = task and task['id'] == task_id and task['status'] in ('SUBMITTED', 'CANCELING')
            try:
                handle = future.result()
                if not active:
                    if handle.accepted and self.goal_handle is not handle:
                        handle.cancel_goal_async()
                    return
                if not handle.accepted:
                    task.update(status='FAILED', message='Nav2 拒绝了导航目标')
                    return
                self.goal_handle = handle
                self._next_result_check = time.monotonic() + 60
                task['status'] = 'CANCELING' if task['cancelRequested'] else 'RUNNING'
                handle.get_result_async().add_done_callback(lambda result: self.on_result(task_id, result))
                if task['cancelRequested']:
                    self.cancel_navigation(task_id)
            except Exception as error:
                if active and task['status'] in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                    task.update(needsResultQuery=True, message=str(error))

    def on_feedback(self, task_id, message):
        with self.lock:
            if self.navigation and self.navigation['id'] == task_id:
                self.navigation['distanceRemaining'] = message.feedback.distance_remaining

    def on_result(self, task_id, future):
        with self.lock:
            task = self.navigation
            if not task or task['id'] != task_id or task['status'] not in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                return
            try:
                result = future.result().status
            except Exception as error:
                task.update(needsResultQuery=True, message=str(error))
                return
            status, message = {
                GoalStatus.STATUS_SUCCEEDED: ('SUCCEEDED', ''),
                GoalStatus.STATUS_CANCELED: ('CANCELED', 'Nav2 已取消目标'),
                GoalStatus.STATUS_ABORTED: ('FAILED', 'Nav2 已中止目标'),
                GoalStatus.STATUS_UNKNOWN: ('FAILED', 'Nav2 无此目标或结果已过期，无法恢复'),
            }.get(result, (None, None))
            if status is None:
                task.update(needsResultQuery=True, message=f'等待 Nav2 终态 ({result})')
                return
            task.update(status=status, message=message)
            if status == 'SUCCEEDED':
                task['distanceRemaining'] = 0.0
            self.goal_handle = None

    def navigation_task(self, task_id, recover=False):
        from unique_identifier_msgs.msg import UUID

        with self.lock:
            task = self.navigation
            if not task or task['id'] != task_id:
                if not recover or len(task_id) != 36:
                    raise NavigationError(404, '网关没有此导航任务')
                if str(uuid.UUID(task_id)) != task_id:
                    raise ValueError('无效导航任务标识')
                if task and task['status'] in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                    raise NavigationError(409, '网关正在跟踪其他目标')
                if not self.navigate.server_is_ready():
                    raise NavigationError(503, '等待 Nav2 导航服务恢复')
                # Query the original action UUID. Recovery must never dispatch another goal.
                task = {'id': task_id, 'status': 'SUBMITTED', 'needsResultQuery': True,
                        'cancelRequested': False, 'message': '正在核对 Nav2 目标'}
                self.navigation, self.goal_handle = task, None
            if task['status'] not in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                return dict(task)
            if not self.navigate.server_is_ready():
                task['needsResultQuery'] = True
                raise NavigationError(503, '等待 Nav2 导航服务恢复')
            if task.get('needsResultQuery') or time.monotonic() >= self._next_result_check:
                service = NavigateThroughPoses.Impl.GetResultService
                if not hasattr(self, '_result_client'):
                    self._result_client = self.create_client(service, '/navigate_through_poses/_action/get_result')
                if not self._result_client.service_is_ready():
                    raise NavigationError(503, 'Nav2 结果服务尚未就绪')
                try:
                    previous = getattr(self, '_result_probe', None)
                    if previous is not None and not previous.done():
                        self._result_client.remove_pending_request(previous)
                    request = service.Request(goal_id=UUID(uuid=list(uuid.UUID(task_id).bytes)))
                    future = self._result_client.call_async(request)
                    self._result_probe = future
                    self._next_result_check = time.monotonic() + 60
                    task['needsResultQuery'] = False
                    future.add_done_callback(lambda done: self.on_result(task_id, done))
                except Exception as error:
                    task['needsResultQuery'] = True
                    raise NavigationError(503, str(error)) from error
            return dict(task)

    def cancel_navigation(self, task_id):
        from action_msgs.srv import CancelGoal
        from unique_identifier_msgs.msg import UUID

        with self.lock:
            task = self.navigation
            if not task or task['id'] != task_id:
                raise NavigationError(404, '网关没有此导航任务')
            if task['status'] not in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                return dict(task)
            if task.get('cancelSent') and (self._cancel_future.done() or time.monotonic() < self._cancel_retry_at):
                return dict(task)
            task.update(status='CANCELING', cancelRequested=True, cancelRejected=False)
            if self.goal_handle is None and 'needsResultQuery' not in task:
                return dict(task)  # The acceptance callback will send this cancellation.
            try:
                if self.goal_handle is not None:
                    future = self.goal_handle.cancel_goal_async()
                else:
                    if not hasattr(self, '_cancel_client'):
                        self._cancel_client = self.create_client(CancelGoal, '/navigate_through_poses/_action/cancel_goal')
                    if not self._cancel_client.service_is_ready():
                        raise NavigationError(503, 'Nav2 取消服务尚未就绪')
                    request = CancelGoal.Request()
                    request.goal_info.goal_id = UUID(uuid=list(uuid.UUID(task_id).bytes))
                    future = self._cancel_client.call_async(request)
                task['cancelSent'] = True
                self._cancel_retry_at = time.monotonic() + 10
                self._cancel_future = future
                future.add_done_callback(lambda done: self._on_cancel_response(task_id, done))
            except Exception as error:
                task.update(cancelSent=False, message=str(error))
                raise NavigationError(503, str(error)) from error
            return dict(task)

    def _on_cancel_response(self, task_id, future):
        with self.lock:
            task = self.navigation
            if not task or task['id'] != task_id or task['status'] != 'CANCELING' or future is not self._cancel_future:
                return
            try:
                response = future.result()
            except Exception as error:
                task.update(cancelSent=False, message=str(error))
                return
            if not any(bytes(info.goal_id.uuid) == uuid.UUID(task_id).bytes for info in response.goals_canceling):
                if response.return_code in (response.ERROR_UNKNOWN_GOAL_ID, response.ERROR_GOAL_TERMINATED):
                    task.update(needsResultQuery=True, message='正在查询取消时的 Nav2 最终结果')
                    return
                task.update(status='RUNNING', cancelRequested=False, cancelSent=False, cancelRejected=True,
                            message=f'Nav2 未接受取消请求 ({response.return_code})')

    def retire_navigation(self, task_id=None):
        # Called after the navigation mode has exited, independently of publishing zero velocity.
        with self.lock:
            task = self.navigation
            if not task or (task_id is not None and task['id'] != task_id):
                return None
            if task['status'] in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                task.update(status='CANCELED', message='导航模式已退出')
                self.goal_handle = None
            return dict(task)


class NavigationError(ValueError):
    def __init__(self, status, message, not_submitted=False):
        super().__init__(message)
        self.status = status
        self.not_submitted = not_submitted


class GatewayHandler(BaseHTTPRequestHandler):
    node = None

    def log_message(self, format, *args):
        return

    def send_json(self, data, status=200):
        body = json.dumps(data).encode()
        self.send_response(status)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def read_json(self):
        size = int(self.headers.get('Content-Length', 0))
        if size <= 0:
            raise ValueError('JSON 请求需要有效的 Content-Length')
        data = json.loads(self.rfile.read(size))
        if not isinstance(data, dict):
            raise ValueError('请求体应为 JSON 对象')
        return data

    def do_GET(self):
        if self.path == '/internal/state':
            self.send_json(self.node.state())
            return
        if self.path == '/internal/robot/map':
            self.send_json(self.node.map_data())
            return
        if self.path == '/internal/robot/cloud':
            self.send_json(self.node.cloud_data())
            return
        if self.path == '/internal/robot/costmaps':
            self.send_json(self.node.costmaps_data())
            return
        if self.path.startswith('/internal/navigation/'):
            parts = self.path.split('/')
            try:
                self.send_json(self.node.navigation_task(parts[3], parts[4:] == ['recover']))
            except NavigationError as error:
                self.send_json({'message': str(error), 'taskMissing': error.status == 404}, error.status)
            except ValueError as error:
                self.send_json({'message': str(error)}, 400)
            return
        self.send_json({'message': '接口不存在'}, 404)

    def do_POST(self):
        try:
            data = self.read_json() if self.path in (
                '/internal/initialpose', '/internal/robot/cmd_vel', '/internal/navigation/start'
            ) else {}
            if self.path == '/internal/initialpose':
                self.node.set_initial_pose(data)
                self.send_json({'ok': True})
            elif self.path == '/internal/robot/reset-localization':
                self.node.reset_pose_confirmation()
                self.send_json({'ok': True})
            elif self.path == '/internal/robot/cmd_vel':
                self.node.command_velocity(data)
                self.send_json({'ok': True})
            elif self.path == '/internal/robot/stop':
                acknowledged = self.node.stop_motion()
                self.send_json({'ok': True} if acknowledged else {
                    'ok': False, 'message': '已发送零速，未确认转换器零指令和底盘静止反馈'},
                    200 if acknowledged else 503)
            elif self.path == '/internal/navigation/start':
                self.send_json(self.node.start_navigation(data), 202)
            elif self.path.startswith('/internal/navigation/') and self.path.endswith('/retire'):
                task = self.node.retire_navigation(self.path.split('/')[-2])
                if task is None:
                    raise NavigationError(404, '网关没有此导航任务')
                self.send_json(task)
            elif self.path.endswith('/cancel'):
                task_id = self.path.split('/')[-2]
                self.send_json(self.node.cancel_navigation(task_id), 202)
            else:
                self.send_json({'message': '接口不存在'}, 404)
        except NavigationError as error:
            self.send_json({'message': str(error), 'notSubmitted': error.not_submitted,
                            'taskMissing': error.status == 404}, error.status)
        except (ValueError, KeyError, json.JSONDecodeError) as error:
            self.send_json({'message': str(error)}, 400)


def main():
    rclpy.init()
    node = RobotGateway()
    GatewayHandler.node = node
    server = ThreadingHTTPServer(('127.0.0.1', 8765), GatewayHandler)
    threading.Thread(target=server.serve_forever, daemon=True).start()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    finally:
        server.shutdown()
        node.destroy_node()
        rclpy.get_default_context().try_shutdown()


if __name__ == '__main__':
    main()
