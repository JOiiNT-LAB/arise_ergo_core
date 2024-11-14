import rclpy
from rclpy.node import Node
from tf2_ros import Buffer, TransformListener
from geometry_msgs.msg import TransformStamped
from jntlb_fwk_msgs.msg import ErgoData

class HumanTFListener(Node):

    def __init__(self):
        super().__init__('human_tf_listener')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Timer per leggere la trasformazione ogni 0.1 secondi
        self.timer = self.create_timer(0.1, self.timer_callback)

    def timer_callback(self):
        try:
            # Recupera la trasformazione tra "base_link" e "camera_link" (esempio)
            transform = self.tf_buffer.lookup_transform('base_link', 'camera_link', rclpy.time.Time())
            self.get_logger().info(f'Transform received: {transform}')
        except Exception as e:
            self.get_logger().warn(f'Could not get transform: {e}')

def main(args=None):
    rclpy.init(args=args)

    human_tf_listener_node = HumanTFListener()
    rclpy.spin(human_tf_listener_node)

    human_tf_listener_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
