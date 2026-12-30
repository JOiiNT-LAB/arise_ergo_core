"""Tests of the nodes themselves: they need ROS and the built messages (colcon test)."""

import time

import pytest

rclpy = pytest.importorskip("rclpy")

from builtin_interfaces.msg import Time  # noqa: E402
from hri_msgs.msg import IdsList  # noqa: E402
from rclpy.executors import SingleThreadedExecutor  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.parameter import Parameter  # noqa: E402
from sensor_msgs.msg import Image  # noqa: E402

from std_msgs.msg import String  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from arise_ergo_msgs.msg import ErgoAlert, ErgoData, ErgoRecord, RULAScore  # noqa: E402
from arise_ergo_core.body_tracker import BodyTracker  # noqa: E402
from arise_ergo_core.ergo_robot_reaction_node import ErgoRobotReactionNode  # noqa: E402
from arise_ergo_core.ergodata_calculator_node import ErgoDataCalculator  # noqa: E402
from arise_ergo_core.lib import alert_lib, hri_lib  # noqa: E402
from arise_ergo_core.record_publisher_node import RecordPublisher  # noqa: E402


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


def test_the_operator_reads_stopped_only_after_the_robot_confirms():
    node, robot = ErgoRobotReactionNode(), Node('robot')
    told, stops = [], []
    robot.create_subscription(String, '/operator_notice', lambda m: told.append(m.data), 10)
    assert spin_until(lambda: node.notice_pub.get_subscription_count() > 0, node, robot)
    told.clear()
    node._add_body('a')
    node._on_alert('a', ErgoAlert(level=alert_lib.LEVEL_CRITICAL))
    assert spin_until(lambda: told, node, robot)
    assert told == [alert_lib.NOT_STOPPED_NOTICE]

    def stop(request, response):
        stops.append(1)
        response.success = True
        return response
    robot.create_service(Trigger, '/stop_sequence', stop)  # the robot comes up late
    assert spin_until(lambda: len(told) > 1, node, robot)
    assert stops == [1]
    assert told[1] == alert_lib.ROBOT_NOTICES[alert_lib.LEVEL_CRITICAL]
    robot.destroy_node()
    node.destroy_node()


def test_the_robot_slows_when_the_detector_is_silent_and_again_after_a_restart():
    node, told = ErgoRobotReactionNode(), []
    listener, robot = Node('listener'), Node('ik_trajectory_node')
    listener.create_subscription(String, '/operator_notice', lambda m: told.append(m.data), 10)
    robot.declare_parameter('speed_scale', 1.0)

    def slow():
        return robot.get_parameter('speed_scale').value == 0.5
    assert spin_until(lambda: slow() and told, node, listener, robot)
    assert told == [alert_lib.BLIND_NOTICE]
    robot.destroy_node()
    assert spin_until(lambda: node.speed_set is None, node, listener)
    robot = Node('ik_trajectory_node')
    robot.declare_parameter('speed_scale', 1.0)
    assert spin_until(slow, node, listener, robot)
    for n in (node, listener, robot):
        n.destroy_node()


def test_the_record_joins_the_scores_and_marks_the_body_out_of_view():
    # On domain 78, not the FIWARE one: a running Orion-LD must not store it.
    node = RecordPublisher(parameter_overrides=[Parameter('fiware_domain', value=78)])
    records, body = [], Node('body')
    node.fiware_node.create_subscription(
        ErgoRecord, '/arise_ergo/operator/ergo_record', records.append, 10)
    fiware = SingleThreadedExecutor(context=node.fiware_context)
    fiware.add_node(node.fiware_node)
    rula = body.create_publisher(RULAScore, hri_lib.body_topic('a', hri_lib.RULA_SCORE), 10)
    ergo = body.create_publisher(ErgoData, hri_lib.body_topic('a', hri_lib.ERGO_DATA), 10)

    def received(count):
        fiware.spin_once(timeout_sec=0.0)
        return len(records) >= count
    node._add_body('a')
    assert spin_until(lambda: rula.get_subscription_count() and ergo.get_subscription_count()
                      and node.publisher.get_subscription_count(), node, body)
    rula.publish(RULAScore(full=6))
    assert spin_until(lambda: node.bodies['a']['rula'].full == 6, node, body)
    ergo.publish(ErgoData(trunk_angle=63.4, trunk_valid=True, in_view=True, session_id='s1'))
    assert spin_until(lambda: received(1), node, body)
    assert (records[0].rula.full, records[0].ergo.trunk_angle) == (6, 63.4)
    node._remove_body('a')
    assert spin_until(lambda: received(2), node, body)
    last = records[1].ergo
    assert (last.in_view, last.trunk_valid, last.session_id) == (False, False, 's1')
    fiware.shutdown()
    body.destroy_node()
    node.destroy_node()


def test_a_depth_image_of_another_moment_is_not_used():
    node = ErgoDataCalculator()
    image = Image(height=1, width=1, step=2, encoding='16UC1', data=bytes([232, 3]))
    image.header.stamp = Time(sec=100)
    node.depth_images.append(image)
    assert node.depth_at_time(Time(sec=100, nanosec=100_000_000)) is not None
    assert node.depth_at_time(Time(sec=101)) is None
    node.destroy_node()
