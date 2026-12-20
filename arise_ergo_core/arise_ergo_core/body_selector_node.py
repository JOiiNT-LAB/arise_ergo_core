import math

import rclpy
from hri_msgs.msg import IdsList
from rclpy.node import Node
from tf2_ros import Buffer, TransformException, TransformListener

from arise_ergo_core.lib import hri_lib
from arise_ergo_core.lib.selector_lib import BodySelector


class BodySelectorNode(Node):
    """Reduces /humans/bodies/tracked to the one body to follow.

    hri_body_detect follows several people and gives each a random id that changes
    whenever the tracker loses and finds them again. In single_body mode the ergonomic
    nodes read /humans/bodies/selected instead: it carries at most one id, the body
    nearest to the camera, kept for as long as it stays tracked (see BodySelector).
    """

    def __init__(self):
        super().__init__('body_selector')
        # Fixed frame the distance is measured in: the same as ergodata_calculator's.
        self.declare_parameter('reference_frame', 'camera_link')
        self.declare_parameter('switch_timeout', 2.0)
        self.declare_parameter('settle_time', 0.5)
        self.selector = BodySelector(self.get_parameter('switch_timeout').value,
                                     self.get_parameter('settle_time').value)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.publisher = self.create_publisher(IdsList, hri_lib.SELECTED_TOPIC, 1)
        self.create_subscription(IdsList, hri_lib.TRACKED_TOPIC, self._on_tracked, 1)
        self.selected = None

    def _distance(self, body_id):
        """Distance of body_<id> from the reference frame, or None if tf has no answer."""
        reference = self.get_parameter('reference_frame').value
        try:
            t = self.tf_buffer.lookup_transform(
                reference, hri_lib.body_frame(body_id), rclpy.time.Time()).transform.translation
        except TransformException:
            return None
        return math.sqrt(t.x ** 2 + t.y ** 2 + t.z ** 2)

    def _on_tracked(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        distances = {}
        for body_id in msg.ids:
            distance = self._distance(body_id)
            if distance is not None:
                distances[body_id] = distance
        selected = self.selector.update(msg.ids, distances, now)
        if selected != self.selected:
            self.get_logger().info(f"Following body: {selected}")
            self.selected = selected
        out = IdsList()
        out.header = msg.header
        out.ids = [selected] if selected else []
        self.publisher.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = BodySelectorNode()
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
