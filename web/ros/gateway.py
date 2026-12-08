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
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateThroughPoses
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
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
        self.pose = None
        self.cloud = {'ready': False, 'status': 'waiting_cloud', 'frame': 'map',
                      'sourceFrame': '', 'pointCount': 0, 'points': [], 'receivedAt': 0}
        self.navigation = None
        self.goal_handle = None
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.on_map, map_qos)
        self.slam_pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/pose', self.on_pose, 10)
        self.pose_sub = self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self.on_pose, 10)
        self.cloud_sub = self.create_subscription(
            PointCloud2, '/cx/lslidar_point_cloud', self.on_cloud, qos_profile_sensor_data)
        self.initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self.navigate = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')

    def on_map(self, message):
        with self.lock:
            self.map_message = message
            self.map_version += 1

    def on_pose(self, message):
        p = message.pose.pose
        q = p.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        with self.lock:
            self.pose = {'x': p.position.x, 'y': p.position.y, 'yaw': yaw}

    def on_cloud(self, message):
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
        cloud = {
            'ready': True, 'status': 'matched', 'frame': 'map', 'sourceFrame': source_frame,
            'pointCount': len(points), 'points': np.round(points[:, :2], 3).tolist(),
            'receivedAt': time.time(),
        }
        with self.lock:
            self.cloud = cloud

    def state(self):
        with self.lock:
            message = self.map_message
            result = {
                'rosOnline': True,
                'mapReady': message is not None,
                'mapVersion': self.map_version,
                'poseReady': self.pose is not None,
                'nav2Ready': self.navigate.server_is_ready(),
                'pose': self.pose,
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
                        'yaw': 0.0,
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

    def cloud_data(self):
        with self.lock:
            return dict(self.cloud)

    def set_initial_pose(self, data):
        with self.lock:
            self.pose = None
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

    def start_navigation(self, data):
        if not self.navigate.server_is_ready():
            raise ValueError('Nav2 导航服务尚未就绪')
        with self.lock:
            if self.navigation and self.navigation['status'] in ('RUNNING', 'CANCELING'):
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
            data = self.read_json()
            if self.path == '/internal/initialpose':
                self.node.set_initial_pose(data)
                self.send_json({'ok': True})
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
