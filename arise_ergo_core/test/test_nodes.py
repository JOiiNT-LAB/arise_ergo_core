"""Tests of the nodes themselves: they need ROS and the built messages (colcon test)."""

import time

import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from hri_msgs.msg import IdsList  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from arise_ergo_core.body_tracker import BodyTracker  # noqa: E402
from arise_ergo_core.ergodata_calculator_node import ErgoDataCalculator  # noqa: E402


@pytest.fixture(autouse=True)
def ros():
    rclpy.init(domain_id=77)
    yield
    rclpy.shutdown()


def spin_until(condition, *nodes, timeout=8.0):
    """Spins the nodes until condition() is true; False if it never is."""
    executor = SingleThreadedExecutor()
    for node in nodes:
        executor.add_node(node)
    end = time.monotonic() + timeout
    while not condition() and time.monotonic() < end:
        executor.spin_once(timeout_sec=0.05)
    executor.shutdown()
    return condition()


def test_the_bodies_are_lost_when_the_detector_goes_silent():
    node, lost = Node('silent_test'), []
    node.declare_parameter('body_min_age', 0.0)
    tracker = BodyTracker(node, lambda body_id: None, lost.append, removal_timeout=0.5)
    tracker._on_tracked(IdsList(ids=['a']))
    assert not tracker.silent
    assert spin_until(lambda: lost == ['a'], node)
    assert tracker.silent
    node.destroy_node()


def test_a_depth_image_of_another_moment_is_not_used():
    node = ErgoDataCalculator()
    image = Image(height=1, width=1, step=2, encoding='16UC1', data=bytes([232, 3]))
    image.header.stamp = Time(sec=100)
    node.depth_images.append(image)
    assert node.depth_at_time(Time(sec=100, nanosec=100_000_000)) is not None
    assert node.depth_at_time(Time(sec=101)) is None
    node.destroy_node()
