import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger
from arise_ergo_msgs.msg import ErgoAlert
from arise_ergo_core.body_tracker import BodyTracker
from arise_ergo_core.lib import alert_lib, hri_lib


class ErgoRobotReactionNode(Node):
    """Makes the robot react to the ergonomic alerts of the people it works with.

    Follows the ergo_alert of every tracked body and acts on the worst level among them:
    on entering CRITICAL it calls `stop_service` (std_srvs/Trigger, ARISE's /stop_sequence);
    on every change it sets the `speed_scale` parameter of `speed_node` (ARISE's
    ik_trajectory_node: `warning_speed_scale` unless OK, 1.0 when OK) and publishes a short
    text for the operator on `notice_topic` (std_msgs/String, shown by ARISE's
    arise_operator_web). A body lost while not OK, or no data from
    the detector, keeps the robot slow (alert_lib.WorstLevel). Only standard interfaces, so the robot side needs no ergo messages.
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

    def _update(self):
        current = self.levels.current
        stop, notice = alert_lib.robot_reaction(self.worst, current)
        self.worst = current
        if stop:
            self._stop_robot()
        if notice is not None:
            if current == alert_lib.LEVEL_WARNING:
                if self.levels.blind:
                    notice = alert_lib.BLIND_NOTICE
                elif self.levels.lost_unsafe:
                    notice = alert_lib.LOST_NOTICE
            self._set_speed(alert_lib.robot_speed_scale(
                current, self.get_parameter('warning_speed_scale').value))
            self.notice_pub.publish(String(data=notice))
            self.get_logger().info(f"Notice: {notice}")

    def _set_speed(self, scale):
        if not self.speed_client.service_is_ready():
            self.get_logger().error(
                f"No {self.speed_client.srv_name}: robot speed NOT set to {scale}")
            return
        param = Parameter(name='speed_scale', value=ParameterValue(
            type=ParameterType.PARAMETER_DOUBLE, double_value=float(scale)))
        self.speed_client.call_async(SetParameters.Request(parameters=[param])).add_done_callback(
            lambda f: self.get_logger().info(
                f"Robot speed_scale {scale}: "
                f"{'set' if f.result().results[0].successful else f.result().results[0].reason}"))

    def _stop_robot(self):
        if not self.stop_client.service_is_ready():
            self.get_logger().error(
                f"CRITICAL posture but no {self.stop_client.srv_name}: robot NOT stopped")
            return
        self.stop_client.call_async(Trigger.Request()).add_done_callback(
            lambda f: self.get_logger().warn(f"Robot stop: {f.result().message}"))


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
