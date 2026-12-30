import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from arise_ergo_msgs.msg import ErgoAlert
from arise_ergo_core.body_tracker import BodyTracker
from arise_ergo_core.lib import alert_lib, hri_lib

# Time (s) the robot has to confirm before the operator is told that it did not.
CONFIRM_TIME = 1.0
# A call with no answer for this long (s) is dropped and sent again.
CALL_TIMEOUT = 3.0


class ErgoRobotReactionNode(Node):
    """Makes the robot react to the ergonomic alerts of the people it works with.

    Follows the ergo_alert of every tracked body and acts on the worst level among them:
    on entering CRITICAL it calls `stop_service` (std_srvs/Trigger, ARISE's /stop_sequence);
    on every change it sets the `speed_scale` parameter of `speed_node` (ARISE's
    ik_trajectory_node: `warning_speed_scale` unless OK, 1.0 when OK) and publishes a short
    text for the operator on `notice_topic` (std_msgs/String, shown by ARISE's
    arise_operator_web). A body lost while not OK, or no data from
    the detector, keeps the robot slow (alert_lib.WorstLevel). The robot is asked again
    until it confirms, and the operator reads "stopped" or "slowed" only after that. Only standard interfaces, so the robot side needs no ergo messages.
    """

    def __init__(self):
        super().__init__('ergo_robot_reaction')
        self.declare_parameter('stop_service', '/stop_sequence')
        self.declare_parameter('notice_topic', '/operator_notice')
        self.declare_parameter('speed_node', '/ik_trajectory_node')
        self.declare_parameter('warning_speed_scale', 0.5)

        self.stop_client = self.create_client(
            Trigger, self.get_parameter('stop_service').value)
        self.speed_client = self.create_client(
            SetParameters, self.get_parameter('speed_node').value + '/set_parameters')
        self.notice_pub = self.create_publisher(
            String, self.get_parameter('notice_topic').value, 10)
        self.subs = {}
        self.levels = alert_lib.WorstLevel()
        self.worst = alert_lib.LEVEL_OK
        # What the robot must do, until it confirms; None: nothing asked / not known.
        self.stop_wanted = False
        self.speed_wanted = None
        self.speed_set = None
        self.calls = {}      # client -> (future, when it was sent)
        # Notice of the current level, the last text published, when the level changed.
        self.notice = None
        self.told = None
        self.since = 0.0
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.create_timer(0.5, self._on_timer)

    def _add_body(self, body_id):
        self.subs[body_id] = self.create_subscription(
            ErgoAlert, hri_lib.body_topic(body_id, hri_lib.ERGO_ALERT),
            lambda msg: self._on_alert(body_id, msg), 10)

    def _remove_body(self, body_id):
        sub = self.subs.pop(body_id, None)
        if sub is not None:
            self.destroy_subscription(sub)
        self.levels.remove(body_id)
        self._update()

    def _on_alert(self, body_id, msg):
        if body_id in self.subs:
            self.levels.report(body_id, msg.level)
            self._update()

    def _on_timer(self):
        self.levels.blind = self.tracker.silent
        self._update()
        if not self.speed_client.service_is_ready():
            self.speed_set = None  # the robot node, restarted, is back at full speed
        self._act()

    def _update(self):
        current = self.levels.current
        stop, notice = alert_lib.robot_reaction(self.worst, current)
        if notice is None:
            return
        if current == alert_lib.LEVEL_WARNING:
            if self.levels.blind:
                notice = alert_lib.BLIND_NOTICE
            elif self.levels.lost_unsafe:
                notice = alert_lib.LOST_NOTICE
        self.worst = current
        self.stop_wanted = stop
        self.speed_wanted = alert_lib.robot_speed_scale(
            current, self.get_parameter('warning_speed_scale').value)
        self.notice, self.told, self.since = notice, None, time.monotonic()
        self._act()

    def _act(self):
        """Asks the robot for what it has not confirmed yet (again, from the timer)."""
        if self.stop_wanted:
            self._call(self.stop_client, Trigger.Request(), self._on_stop)
        if self.speed_wanted is not None and self.speed_set != self.speed_wanted:
            scale = float(self.speed_wanted)
            param = Parameter(name='speed_scale', value=ParameterValue(
                type=ParameterType.PARAMETER_DOUBLE, double_value=scale))
            self._call(self.speed_client, SetParameters.Request(parameters=[param]),
                       lambda answer: self._on_speed(scale, answer))
        self._tell()

    def _call(self, client, request, on_answer):
        future, sent = self.calls.get(client, (None, 0.0))
        if future is not None and not future.done():
            if time.monotonic() - sent < CALL_TIMEOUT:
                return
            client.remove_pending_request(future)
        if not client.service_is_ready():
            self.get_logger().error(f"No {client.srv_name}: robot not reached, retrying",
                                    throttle_duration_sec=5.0)
            return
        future = client.call_async(request)
        self.calls[client] = (future, time.monotonic())
        future.add_done_callback(lambda f: on_answer(f.result()))

    def _on_stop(self, answer):
        self.get_logger().warn(f"Robot stop: {answer.message}")
        if answer.success:
            self.stop_wanted = False
            self._tell()

    def _on_speed(self, scale, answer):
        result = answer.results[0]
        self.get_logger().info(
            f"Robot speed_scale {scale}: {'set' if result.successful else result.reason}")
        if result.successful:
            self.speed_set = scale
            self._act()  # the level may have changed meanwhile

    def _tell(self):
        """Tells the operator what the robot has confirmed, or that it has not."""
        text = self.notice
        if self.stop_wanted:
            text = alert_lib.NOT_STOPPED_NOTICE
        elif self.worst == alert_lib.LEVEL_WARNING and self.speed_set != self.speed_wanted:
            text = alert_lib.NOT_SLOWED_NOTICE
        if text is not self.notice and time.monotonic() - self.since < CONFIRM_TIME:
            return
        if text is not None and text != self.told:
            self.told = text
            self.notice_pub.publish(String(data=text))
            self.get_logger().info(f"Notice: {text}")


def main(args=None):
    rclpy.init(args=args)
    node = ErgoRobotReactionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
