from unittest import TestCase
from unittest.mock import Mock

import rclpy
from sensor_msgs.msg import NavSatStatus

from libnmea_navsat_driver.driver import Ros2NMEADriver


class TestDriver(TestCase):
    def setUp(self):
        rclpy.init(args=[])
        self.addCleanup(rclpy.shutdown)
        self.driver = Ros2NMEADriver()
        self.addCleanup(self.driver.destroy_node)
        self.driver.fix_pub = Mock()
        self.driver.vel_pub = Mock()
        self.driver.heading_pub = Mock()
        self.driver.time_ref_pub = Mock()

    def test_vtg_follows_the_latest_gga_fix(self):
        vtg = '$GPVTG,0.0,T,,M,10.0,N,18.52,K*5F'
        sps = '$GPGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*69'
        no_fix = '$GPGGA,123519.00,4807.038,N,01131.000,E,0,08,0.9,545.4,M,46.9,M,,*68'

        self.driver.add_sentence(vtg, 'gps')
        self.driver.vel_pub.publish.assert_not_called()

        self.driver.add_sentence(sps, 'gps')
        status = self.driver.fix_pub.publish.call_args.args[0].status.status
        self.assertEqual(status, NavSatStatus.STATUS_FIX)
        self.driver.add_sentence(vtg, 'gps')
        self.driver.vel_pub.publish.assert_called_once()
        velocity = self.driver.vel_pub.publish.call_args.args[0].twist.linear
        self.assertAlmostEqual(velocity.x, 0.0)
        self.assertAlmostEqual(velocity.y, 10 * 1852 / 3600)

        self.driver.vel_pub.reset_mock()
        self.driver.add_sentence(no_fix, 'gps')
        self.driver.add_sentence(vtg, 'gps')
        self.driver.vel_pub.publish.assert_not_called()

    def test_zero_heading_is_published(self):
        self.driver.add_sentence('$GPHDT,0.0,T*35', 'gps')
        self.driver.heading_pub.publish.assert_called_once()
        heading = self.driver.heading_pub.publish.call_args.args[0]
        self.assertEqual(heading.header.frame_id, 'gps')
        q = heading.quaternion
        self.assertEqual((q.x, q.y, q.z, q.w), (0.0, 0.0, 0.0, 1.0))

    def test_empty_heading_is_ignored(self):
        self.driver.add_sentence('$GPHDT,,T*1B', 'gps')
        self.driver.heading_pub.publish.assert_not_called()

    def test_malformed_heading_is_ignored(self):
        self.driver.add_sentence('$GPHDT,bad,T*7C', 'gps')
        self.driver.heading_pub.publish.assert_not_called()

    def test_infinite_heading_is_ignored(self):
        self.driver.add_sentence('$GPHDT,inf,T*7A', 'gps')
        self.driver.heading_pub.publish.assert_not_called()
