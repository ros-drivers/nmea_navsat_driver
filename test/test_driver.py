from unittest.mock import Mock

import pytest
import rclpy
from sensor_msgs.msg import NavSatStatus

from libnmea_navsat_driver.driver import Ros2NMEADriver


@pytest.fixture
def driver():
    rclpy.init(args=[])
    node = Ros2NMEADriver()
    node.fix_pub = Mock()
    node.vel_pub = Mock()
    node.heading_pub = Mock()
    node.time_ref_pub = Mock()
    try:
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_vtg_follows_the_latest_gga_fix(driver):
    vtg = '$GPVTG,0.0,T,,M,10.0,N,18.52,K*5F'
    sps = '$GPGGA,123519.00,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*69'
    no_fix = '$GPGGA,123519.00,4807.038,N,01131.000,E,0,08,0.9,545.4,M,46.9,M,,*68'

    driver.add_sentence(vtg, 'gps')
    driver.vel_pub.publish.assert_not_called()

    driver.add_sentence(sps, 'gps')
    assert driver.fix_pub.publish.call_args.args[0].status.status == NavSatStatus.STATUS_FIX
    driver.add_sentence(vtg, 'gps')
    driver.vel_pub.publish.assert_called_once()
    velocity = driver.vel_pub.publish.call_args.args[0].twist.linear
    assert velocity.x == pytest.approx(0.0)
    assert velocity.y == pytest.approx(10 * 1852 / 3600)

    driver.vel_pub.reset_mock()
    driver.add_sentence(no_fix, 'gps')
    driver.add_sentence(vtg, 'gps')
    driver.vel_pub.publish.assert_not_called()


def test_zero_heading_is_published(driver):
    driver.add_sentence('$GPHDT,0.0,T*35', 'gps')
    driver.heading_pub.publish.assert_called_once()
    heading = driver.heading_pub.publish.call_args.args[0]
    assert heading.header.frame_id == 'gps'
    q = heading.quaternion
    assert (q.x, q.y, q.z, q.w) == (0.0, 0.0, 0.0, 1.0)


@pytest.mark.parametrize('sentence', [
    '$GPHDT,,T*1B',
    '$GPHDT,bad,T*7C',
    '$GPHDT,inf,T*7A',
])
def test_invalid_heading_is_ignored(driver, sentence):
    driver.add_sentence(sentence, 'gps')
    driver.heading_pub.publish.assert_not_called()
