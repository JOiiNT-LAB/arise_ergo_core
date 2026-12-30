"""Tests of the nodes themselves: they need ROS and the built messages (colcon test)."""

import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from arise_ergo_core.ergodata_calculator_node import ErgoDataCalculator  # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init(domain_id=77)
    yield
    rclpy.shutdown()


def test_a_depth_image_of_another_moment_is_not_used():
    node = ErgoDataCalculator()
    image = Image(height=1, width=1, step=2, encoding='16UC1', data=bytes([232, 3]))
    image.header.stamp = Time(sec=100)
    node.depth_images.append(image)
    assert node.depth_at_time(Time(sec=100, nanosec=100_000_000)) is not None
    assert node.depth_at_time(Time(sec=101)) is None
    node.destroy_node()
