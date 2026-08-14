import rclpy
from lib import reba_lib as rb
from rclpy.node import Node
from jntlb_fwk_msgs.msg import ErgoData, RebaScore


class RebaCalculator(Node):

    def __init__(self):
        super().__init__('reba_calculator')

        self.subscription = self.create_subscription(
            ErgoData,
            '/ergo_data',
            self.ergo_data_callback,
            10
        )

        self.reba_score_pub = self.create_publisher(
            RebaScore,
            'reba_score',
            10
        )

    def ergo_data_callback(self, msg):
        reba_score_msg = rb.compute_score(msg)
        self.reba_score_pub.publish(reba_score_msg)


def main(args=None):
    rclpy.init(args=args)

    node = RebaCalculator()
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
