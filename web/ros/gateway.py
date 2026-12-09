#!/usr/bin/env python3
import json
import math
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import numpy as np
import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener


def transform_points(points, transform):
    q, t = transform.rotation, transform.translation
    rotation = np.array([
        [1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y - q.z * q.w), 2 * (q.x * q.z + q.y * q.w)],
        [2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z - q.x * q.w)],
        [2 * (q.x * q.z - q.y * q.w), 2 * (q.y * q.z + q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)],
    ])
    return points @ rotation.T + [t.x, t.y, t.z]


class RobotGateway(Node):
    def __init__(self):
        super().__init__('inspection_robot_web_gateway')
        self.lock = threading.RLock()
        self.map_message = None
        self.map_version = 0
        self.costmap_messages = {'local': None, 'global': None}
        self.costmap_received_at = {'local': 0, 'global': 0}
        self.pose = None
        self.initial_pose_sent_at = 0
        self.last_cloud_received_at = 0
        self.last_odom_received_at = 0
        self.cloud = {'ready': False, 'status': 'waiting_cloud', 'frame': 'map',
                      'sourceFrame': '', 'pointCount': 0, 'points': [], 'receivedAt': 0}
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
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/cx/lslidar_point_cloud', self.on_cloud, qos_profile_sensor_data)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.navigate = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')

    def on_map(self, message):
        with self.lock:
            self.map_message = message
            self.map_version += 1

    def on_costmap(self, name, message):
        with self.lock:
            self.costmap_messages[name] = message
            self.costmap_received_at[name] = time.time()

    def on_pose(self, message, source):
        p = message.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.pose = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw,
                         'source': source, 'receivedAt': time.time()}

    def on_odom(self, message):
        with self.lock:
            self.last_odom_received_at = time.time()

    def on_cloud(self, message):
        with self.lock:
            self.last_cloud_received_at = time.time()
        source_frame = message.header.frame_id
        stamp = Time.from_msg(message.header.stamp)
        try:
            map_tf = self.tf.lookup_transform('map', source_frame, stamp,
                                              timeout=Duration(seconds=0.05)).transform
            scan_tf = self.tf.lookup_transform('laser_scan', source_frame, stamp,
                                               timeout=Duration(seconds=0.05)).transform
        except TransformException:
            with self.lock:
                self.cloud = {'ready': False, 'status': 'waiting_transform', 'frame': 'map',
                              'sourceFrame': source_frame, 'pointCount': 0, 'points': [], 'receivedAt': 0}
            return

        data = point_cloud2.read_points(message, field_names=('x', 'y', 'z'), skip_nans=True)
        points = np.column_stack((data['x'], data['y'], data['z']))
        scan_points = transform_points(points, scan_tf)
        ranges = np.linalg.norm(scan_points[:, :2], axis=1)
        visible = ((scan_points[:, 2] >= -0.65) & (scan_points[:, 2] <= 0.15)
                   & (ranges >= 0.53) & (ranges <= 16.0))
        points = transform_points(points[visible], map_tf)
        points = points[::max(1, math.ceil(len(points) / 1200))]
        with self.lock:
            map_message = self.map_message
        cloud = {
            'ready': True, 'status': 'matched', 'frame': 'map', 'sourceFrame': source_frame,
            'pointCount': len(points), 'points': np.round(points[:, :2], 3).tolist(),
            'matchScore': self.map_match_score(points[:, :2], map_message),
            'receivedAt': time.time(),
        }
        with self.lock:
            self.cloud = cloud

    def state(self):
        now = time.time()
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
            odom_ready = now - self.last_odom_received_at < 2.5
            cloud_ready = now - self.last_cloud_received_at < 2.5
            pose_ready = pose is not None and now - pose['receivedAt'] < 2.5
            pose_confirmed = (pose_ready and pose['source'] == '/amcl_pose'
                              and pose['receivedAt'] >= self.initial_pose_sent_at > 0)
            slam_ready = (('slam_toolbox', '/') in nodes and message is not None
                          and pose_ready and pose['source'] == '/pose')
            car_ready = not missing_nodes and odom_ready and cloud_ready
            result = {
                'rosOnline': True,
                'carReady': car_ready,
                'carDiagnostics': {
                    'missingNodes': missing_nodes,
                    'wheelOdomReady': odom_ready,
                    'pointCloudReady': cloud_ready,
                },
                'slamReady': slam_ready,
                'mapReady': message is not None,
                'mapVersion': self.map_version,
                'poseReady': pose_ready,
                'poseConfirmed': pose_confirmed,
                'nav2Ready': self.navigate.server_is_ready(),
                'pose': pose,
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
            if not message:
                return {'ready': False}
            origin = message.info.origin
            q = origin.orientation
            return {
                'ready': True,
                'width': message.info.width,
                'height': message.info.height,
                'resolution': message.info.resolution,
                'origin': {
                    'x': origin.position.x,
                    'y': origin.position.y,
                    'yaw': math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z),
                },
                'data': list(message.data),
            }

    def costmap_layer_data(self, message, received_at):
        if message is None:
            return {'ready': False, 'status': 'waiting'}
        source_frame = message.header.frame_id.lstrip('/')
        origin = message.info.origin
        q = origin.orientation
        yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
        if source_frame == 'map':
            x, y = origin.position.x, origin.position.y
        else:
            try:
                transform = self.tf.lookup_transform(
                    'map', source_frame, Time(), timeout=Duration(seconds=0.05)).transform
            except TransformException:
                return {'ready': False, 'status': 'waiting_transform', 'sourceFrame': source_frame}
            position = transform_points(
                np.array([[origin.position.x, origin.position.y, origin.position.z]]), transform)[0]
            x, y = position[:2]
            q = transform.rotation
            yaw += math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
        return {
            'ready': True,
            'status': 'ready',
            'width': message.info.width,
            'height': message.info.height,
            'resolution': message.info.resolution,
            'origin': {'x': x, 'y': y, 'yaw': yaw},
            'sourceFrame': source_frame,
            'receivedAt': received_at,
            'data': list(message.data),
        }

    def costmaps_data(self):
        with self.lock:
            messages = dict(self.costmap_messages)
            received_at = dict(self.costmap_received_at)
        return {name: self.costmap_layer_data(messages[name], received_at[name])
                for name in ('local', 'global')}

    def cloud_data(self):
        with self.lock:
            return dict(self.cloud)

    def map_match_score(self, points, message):
        if message is None or not len(points):
            return None
        info = message.info
        origin = info.origin
        q = origin.orientation
        yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
        dx, dy = points[:, 0] - origin.position.x, points[:, 1] - origin.position.y
        col = np.floor((math.cos(yaw) * dx + math.sin(yaw) * dy) / info.resolution).astype(int)
        row = np.floor((-math.sin(yaw) * dx + math.cos(yaw) * dy) / info.resolution).astype(int)
        grid = np.asarray(message.data).reshape(info.height, info.width)
        matches = np.zeros(len(points), dtype=bool)
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                r, c = row + dr, col + dc
                inside = (r >= 0) & (r < info.height) & (c >= 0) & (c < info.width)
                matches[inside] |= grid[r[inside], c[inside]] >= 50
        return float(matches.mean())

    def set_initial_pose(self, data):
        message = PoseWithCovarianceStamped()
        message.header.frame_id = 'map'
        message.header.stamp = self.get_clock().now().to_msg()
        message.pose.pose.position.x = float(data['x'])
        message.pose.pose.position.y = float(data['y'])
        yaw = float(data.get('yaw', 0.0))
        message.pose.pose.orientation.z = math.sin(yaw / 2)
        message.pose.pose.orientation.w = math.cos(yaw / 2)
        message.pose.covariance[0] = 0.25
        message.pose.covariance[7] = 0.25
        message.pose.covariance[35] = 0.0685
        self.initial_pose_pub.publish(message)
        with self.lock:
            self.initial_pose_sent_at = time.time()

    def reset_pose_confirmation(self):
        with self.lock:
            self.initial_pose_sent_at = 0
            self.pose = None

    def command_velocity(self, data):
        message = Twist()
        message.linear.x = float(data.get('linearX', 0))
        message.angular.z = float(data.get('angularZ', 0))
        self.cmd_vel_pub.publish(message)

    def stop_motion(self):
        self.cmd_vel_pub.publish(Twist())
        acknowledged = self.cmd_vel_pub.wait_for_all_acked(Duration(seconds=1))
        with self.lock:
            self.navigation = None
            self.goal_handle = None
        return acknowledged

    def start_navigation(self, data):
        state = self.state()
        if not state['nav2Ready']:
            raise ValueError('Nav2 导航服务尚未就绪')
        if not state['carReady']:
            raise ValueError('整机驱动尚未就绪')
        if not state['poseConfirmed']:
            raise ValueError('等待初始位姿完成定位确认')
        with self.lock:
            if self.navigation and self.navigation['status'] in ('SUBMITTED', 'RUNNING', 'CANCELING'):
                raise ValueError('当前已有导航任务')
            task_id = uuid.uuid4().hex
            self.navigation = {'id': task_id, 'status': 'SUBMITTED', 'distanceRemaining': None,
                               'cancelRequested': False}

        goal = NavigateThroughPoses.Goal()
        for point in data['points']:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.header.stamp = self.get_clock().now().to_msg()
            pose.pose.position.x = float(point['x'])
            pose.pose.position.y = float(point['y'])
            yaw = float(point.get('yaw', 0.0))
            pose.pose.orientation.z = math.sin(yaw / 2)
            pose.pose.orientation.w = math.cos(yaw / 2)
            goal.poses.append(pose)
        future = self.navigate.send_goal_async(goal, feedback_callback=lambda msg: self.on_feedback(task_id, msg))
        future.add_done_callback(lambda result: self.on_goal_response(task_id, result))
        return {'id': task_id, 'status': 'SUBMITTED'}

    def on_goal_response(self, task_id, future):
        handle = future.result()
        with self.lock:
            if not self.navigation or self.navigation['id'] != task_id:
                if handle.accepted:
                    handle.cancel_goal_async()
                return
            if not handle.accepted:
                self.navigation = {'id': task_id, 'status': 'FAILED', 'message': 'Nav2 拒绝了导航目标'}
                return
            self.goal_handle = handle
            cancel_requested = self.navigation['cancelRequested']
            self.navigation['status'] = 'CANCELING' if cancel_requested else 'RUNNING'
            self.navigation['distanceRemaining'] = None
        if cancel_requested:
            handle.cancel_goal_async()
        handle.get_result_async().add_done_callback(lambda result: self.on_result(task_id, result))

    def on_feedback(self, task_id, message):
        with self.lock:
            if self.navigation and self.navigation['id'] == task_id:
                self.navigation['distanceRemaining'] = message.feedback.distance_remaining

    def on_result(self, task_id, future):
        result = future.result()
        status = 'SUCCEEDED' if result.status == GoalStatus.STATUS_SUCCEEDED else (
            'CANCELED' if result.status == GoalStatus.STATUS_CANCELED else 'FAILED')
        with self.lock:
            if self.navigation and self.navigation['id'] == task_id:
                self.navigation['status'] = status
                self.navigation['distanceRemaining'] = 0.0 if status == 'SUCCEEDED' else self.navigation.get('distanceRemaining')
                self.goal_handle = None

    def cancel_navigation(self, task_id):
        with self.lock:
            if not self.navigation or self.navigation['id'] != task_id:
                raise ValueError('导航任务不存在')
            self.navigation['status'] = 'CANCELING'
            self.navigation['cancelRequested'] = True
            handle = self.goal_handle
        if handle:
            handle.cancel_goal_async()
        return {'id': task_id, 'status': 'CANCELING'}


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
        return json.loads(self.rfile.read(int(self.headers['Content-Length'])))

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
            task_id = self.path.rsplit('/', 1)[-1]
            with self.node.lock:
                task = self.node.navigation
            if task and task['id'] == task_id:
                self.send_json(task)
            else:
                self.send_json({'message': '导航任务不存在'}, 404)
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
                self.send_json({'ok': acknowledged}, 200 if acknowledged else 503)
            elif self.path == '/internal/navigation/start':
                self.send_json(self.node.start_navigation(data), 202)
            elif self.path.endswith('/cancel'):
                task_id = self.path.split('/')[-2]
                self.send_json(self.node.cancel_navigation(task_id), 202)
            else:
                self.send_json({'message': '接口不存在'}, 404)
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
        rclpy.shutdown()


if __name__ == '__main__':
    main()
