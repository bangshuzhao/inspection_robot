"""Offline gateway motion tests. Run with unittest in the sourced ROS workspace."""
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

if __package__:
    from . import gateway
else:
    import gateway


class GatewayMotionTest(unittest.TestCase):
    def setUp(self):
        self.now_ns = 10_000_000_000
        clock = SimpleNamespace(now=lambda: gateway.Time(nanoseconds=self.now_ns),
                                monotonic=lambda: self.now_ns / 1e9)
        patch_time = patch.object(gateway, 'time', clock)
        patch_time.start()
        self.addCleanup(patch_time.stop)
        self.sent = []
        self.node = gateway.RobotGateway.__new__(gateway.RobotGateway)
        self.node.get_clock = lambda: clock
        self.node.cmd_vel_pub = SimpleNamespace(publish=self.sent.append)
        self.node.lock = threading.RLock()
        self.node.stop_lock = threading.Lock()
        self.node.stop_feedback = threading.Condition(self.node.lock)
        self.node.stop_after_ns = None
        self.node.teleop_deadline = self.node.odom_stamp_ns = self.node.map_epoch_start_ns = 0

    def odom(self, offset_ms, vx=0.0, wz=0.0):
        msg = gateway.Odometry()
        msg.header.stamp = gateway.Time(nanoseconds=self.now_ns + offset_ms * 1_000_000).to_msg()
        msg.twist.twist.linear.x = vx
        msg.twist.twist.angular.z = wz
        return msg

    def stop_with(self, *messages):
        incoming = iter(messages)

        def wait_for(predicate, timeout):
            self.now_ns += round(timeout * 1e9)
            msg = next(incoming, None)
            if isinstance(msg, gateway.Odometry):
                self.node.on_odom(msg)
            elif msg is not None:
                self.node.on_converted_command(msg)
            return predicate()

        with patch.object(self.node.stop_feedback, 'wait_for', wait_for):
            result = self.node.stop_motion()
        self.assertTrue(self.sent)
        self.assertTrue(all(msg == gateway.Twist() for msg in self.sent))
        self.assertIsNone(self.node.stop_after_ns)
        return result

    def test_three_fresh_stationary_samples_and_zero_conversion(self):
        zero = gateway.CtrlCmd(ctrl_cmd_gear=6)
        self.assertTrue(self.stop_with(zero, self.odom(10, -0.005, 0.01),
                                       self.odom(20), self.odom(30)))

    def test_old_duplicate_and_out_of_order_odom_do_not_count(self):
        zero = gateway.CtrlCmd(ctrl_cmd_gear=6)
        samples = [self.odom(ms) for ms in (-10, 0, 10, 10, 20, 15)]
        self.assertFalse(self.stop_with(zero, *samples))

    def test_out_of_range_velocity_resets_stationary_streak(self):
        for vx, wz in [(-0.006, 0.0), (0.0, -0.011)]:
            with self.subTest(vx=vx, wz=wz):
                self.assertFalse(self.stop_with(gateway.CtrlCmd(ctrl_cmd_gear=6),
                    self.odom(10), self.odom(20), self.odom(30, vx, wz), self.odom(40), self.odom(50)))

    def test_fresh_odom_requires_current_zero_conversion(self):
        zero = gateway.CtrlCmd(ctrl_cmd_gear=6)
        moving = gateway.CtrlCmd(ctrl_cmd_gear=6, ctrl_cmd_angular=1.0)
        for commands in [(), (moving,), (zero, moving)]:
            with self.subTest(commands=commands):
                self.node.on_converted_command(zero)  # CtrlCmd has no header; this arrived before stop.
                self.assertFalse(self.stop_with(*commands, self.odom(10), self.odom(20), self.odom(30)))

    def test_teleop_renewal_and_expiry_publish_one_zero(self):
        self.node.command_velocity({'linearX': 0.15})
        self.now_ns += 400_000_000
        self.node.command_velocity({'angularZ': -0.5})
        self.now_ns += 599_000_000
        self.node.expire_teleop()
        self.assertEqual([(m.linear.x, m.angular.z) for m in self.sent], [(0.15, 0.0), (0.0, -0.5)])
        self.now_ns += 1_000_000
        self.node.expire_teleop()
        self.now_ns += 1_000_000_000
        self.node.expire_teleop()
        self.assertEqual(self.sent[2:], [gateway.Twist()])

    def test_explicit_zero_cancels_teleop_expiry(self):
        self.node.command_velocity({'linearX': 0.15})
        self.node.command_velocity({'linearX': 0.0})
        self.now_ns += 1_000_000_000
        self.node.expire_teleop()
        self.assertEqual(self.sent[1:], [gateway.Twist()])


if __name__ == '__main__':
    unittest.main()
