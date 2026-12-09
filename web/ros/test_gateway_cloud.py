"""Offline point cloud tests using Humble messages and an in-memory TF buffer."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Header

if __package__:
    from . import gateway
else:
    import gateway


class GatewayCloudTest(unittest.TestCase):
    def setUp(self):
        self.ros_ms, self.elapsed_ms = 100_000, 0
        clock = SimpleNamespace(now=lambda: self.stamp(self.ros_ms),
                                time=lambda: 7000 + self.elapsed_ms / 1000,
                                monotonic=lambda: self.elapsed_ms / 1000)
        replace_time = patch.object(gateway, 'time', clock)
        replace_time.start()
        self.addCleanup(replace_time.stop)
        self.node = gateway.RobotGateway.__new__(gateway.RobotGateway)
        self.node.lock = threading.RLock()
        self.node.get_clock = lambda: clock
        self.node.map_epoch = self.node.map_epoch_start_ns = self.node.map_stamp_ns = self.node.map_version = 0
        self.node.tf = gateway.Buffer()
        grid = gateway.OccupancyGrid()
        grid.header = Header(frame_id='map', stamp=self.stamp(99_000).to_msg())
        grid.info.width = grid.info.height = 1
        grid.info.resolution = grid.info.origin.orientation.w = 1.
        grid.data = [0]
        self.node.on_map(grid)
        mount = TransformStamped(header=Header(frame_id='laser_scan'), child_frame_id='lidar')
        mount.transform.rotation.w = 1.
        self.node.tf.set_transform_static(mount, 'test')

    @staticmethod
    def stamp(ms):
        return gateway.Time(nanoseconds=ms * 1_000_000)

    def advance(self, ms):
        self.ros_ms += ms
        self.elapsed_ms += ms

    def receive(self, stamp_ms):
        header = Header(frame_id='lidar', stamp=self.stamp(stamp_ms).to_msg())
        self.node.on_cloud(gateway.point_cloud2.create_cloud_xyz32(header, [(1., 0., 0.)]))

    def map_tf(self, stamp_ms, x=0.):
        transform = TransformStamped(header=Header(frame_id='map', stamp=self.stamp(stamp_ms).to_msg()),
                                     child_frame_id='laser_scan')
        transform.transform.rotation.w = 1.
        transform.transform.translation.x = x
        self.node.tf.set_transform(transform, 'test')

    def test_delayed_stream_selects_newest_transformable_frame(self):
        for lag_ms in (100, 200, 300):
            with self.subTest(lag_ms=lag_ms):
                self.node._clear_overlays()
                self.node.tf.clear()
                start_ms = self.elapsed_ms
                for i in range(18):
                    acquired = self.ros_ms - 1100
                    self.map_tf(acquired - lag_ms, float(i))
                    self.receive(acquired)
                    self.node.project_pending_cloud()
                    result = self.node.cloud_data()
                    if 100 * i < lag_ms:
                        self.assertEqual(result['status'], 'waiting_transform')
                    else:
                        self.assertEqual(result['points'], [[1. + i, 0.]])
                        self.assertAlmostEqual(result['receivedAt'], 7000 + (start_ms + 100*i - lag_ms) / 1000)
                    self.advance(100)

    def test_retry_without_another_arrival_and_keep_original_receipt(self):
        acquired = self.ros_ms - 1100
        self.receive(acquired)
        self.node.project_pending_cloud()
        self.assertEqual(self.node.cloud_data()['status'], 'waiting_transform')
        self.advance(300)
        self.map_tf(acquired)
        self.node.project_pending_cloud()
        self.assertTrue(self.node.cloud_data()['ready'])
        self.assertEqual(self.node.cloud_data()['receivedAt'], 7000.)
        self.advance(699)
        self.receive(acquired)  # Duplicate delivery cannot renew the cached frame.
        self.assertTrue(self.node.cloud_data()['ready'])
        self.advance(1)
        self.assertEqual(self.node.cloud_data()['status'], 'stale')
        self.assertEqual(self.node.cloud_data()['points'], [])

    def test_acquisition_age_expires_before_arrival_limit(self):
        acquired = self.ros_ms - 2400
        self.map_tf(acquired)
        self.receive(acquired)
        self.node.project_pending_cloud()
        self.advance(99)
        self.assertTrue(self.node.cloud_data()['ready'])
        self.advance(1)
        self.assertEqual(self.node.cloud_data()['status'], 'stale')
        self.advance(100)
        self.receive(self.ros_ms - 2550)
        self.node.project_pending_cloud()
        self.assertFalse(self.node.cloud_data()['ready'])

    def test_costmap_uses_fresh_frame_until_new_transform_arrives(self):
        from copy import deepcopy
        for stamp in (99_600, 100_000):
            layer = deepcopy(self.node.map_message)
            layer.header = Header(frame_id='laser_scan', stamp=self.stamp(stamp).to_msg())
            self.node.on_costmap('local', layer)
        self.map_tf(99_600, 0.5)
        self.assertEqual(self.node.costmaps_data()['local']['origin']['x'], 0.5)
        self.map_tf(100_000, 1.)
        self.assertEqual(self.node.costmaps_data()['local']['origin']['x'], 1.)
        self.advance(1501)
        self.assertFalse(self.node.costmaps_data()['local']['ready'])

    def test_pending_frames_cannot_be_revived_after_expiry_or_reset(self):
        acquired = self.ros_ms - 1100
        self.receive(acquired)
        self.advance(1000)
        self.map_tf(acquired)
        self.node.project_pending_cloud()
        self.assertEqual(self.node.cloud_data()['status'], 'stale')
        self.receive(self.ros_ms - 1100)
        self.node.reset_map_layers()
        self.node.project_pending_cloud()
        self.assertEqual(self.node.cloud_data()['status'], 'waiting_map')
        self.assertFalse(self.node.pending_clouds)


if __name__ == '__main__':
    unittest.main()
