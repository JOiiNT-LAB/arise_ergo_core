import rclpy
from rclpy.node import Node
from jntlb_fwk_msgs.msg import ErgoData  # Make sure to replace `your_package_name` with your actual package name
import random  # For generating random values; replace with actual data as needed


class ErgoAnglesPublisher(Node):
    def __init__(self):
        super().__init__('ergo_angles_publisher')
        
        # Create a publisher for the ErgoData message
        self.publisher_ = self.create_publisher(ErgoData, 'ergo_angles_topic', 10)
        
        # Timer to publish messages at a regular interval (1 Hz)
        timer_period = 1.0  # seconds
        self.timer = self.create_timer(timer_period, self.publish_angles)
        
        # Initialize the message instance
        self.msg = ErgoData()

    def set_angles(self):
        # Assign random values for demonstration purposes
        self.msg.left_arm_angle             = 0.0  # da 0 a 90
        self.msg.right_arm_angle            = 0.0  # da 0 a 90
        self.msg.left_arm_abduction_angle   = 0.0  # da 0 a 90
        self.msg.right_arm_abduction_angle  = 0.0  # da 0 a 90
        self.msg.left_elbow_angle           = 0.0 # da 0 a 135
        self.msg.right_elbow_angle          = 0.0 # da 0 a 135
        self.msg.left_wrist_angle           = 0.0 # da 0 a 180
        self.msg.right_wrist_angle          = 0.0 # da 0 a 180

        self.msg.neck_angle                 = 0.0 # da 0 a 45
        self.msg.neck_frontal_angle         = 0.0 # da 0 a 45
        self.msg.neck_bending_angle         = 0.0 # da 0 a 45

        self.msg.trunk_angle                = 0.0 # da 0 a 60
        self.msg.trunk_bending_angle        = 0.0 # da 0 a 60
        self.msg.trunk_twisting_angle       = 0.0 # da 0 a 60

        self.msg.left_arm_outline_angle     = 0.0 # da 0 a 180
        self.msg.right_arm_outline_angle    = 0.0 # da 0 a 180

        self.msg.left_arm_midline_angle     = 0.0 # da 0 a 180
        self.msg.right_arm_midline_angle    = 0.0 # da 0 a 180

        self.msg.left_shoulder_angle        = 0.0 # da 0 a 180
        self.msg.right_shoulder_angle       = 0.0 # da 0 a 180

        self.msg.left_leg_angle             = 0.0  # da 0 a 90
        self.msg.right_leg_angle            = 0.0  # da 0 a 90
        self.msg.left_knee_angle            = 0.0 # da 0 a 135
        self.msg.right_knee_angle           = 0.0 # da 0 a 135

        self.msg.external_load              = 0.0  # da 0 a 50
        self.msg.speed                      = 0.0   # da 0 a 5

    def random_angles(self):
        # Assign random values for demonstration purposes
        self.msg.left_arm_angle = random.uniform(0.0, 90.0)
        self.msg.right_arm_angle = random.uniform(0.0, 90.0)
        self.msg.left_arm_abduction_angle = random.uniform(0.0, 90.0)
        self.msg.right_arm_abduction_angle = random.uniform(0.0, 90.0)
        self.msg.left_elbow_angle = random.uniform(0.0, 135.0)
        self.msg.right_elbow_angle = random.uniform(0.0, 135.0)
        self.msg.left_wrist_angle = random.uniform(0.0, 180.0)
        self.msg.right_wrist_angle = random.uniform(0.0, 180.0)

        self.msg.neck_angle = random.uniform(0.0, 45.0)
        self.msg.neck_frontal_angle = random.uniform(0.0, 45.0)
        self.msg.neck_bending_angle = random.uniform(0.0, 45.0)

        self.msg.trunk_angle = random.uniform(0.0, 60.0)
        self.msg.trunk_bending_angle = random.uniform(0.0, 60.0)
        self.msg.trunk_twisting_angle = random.uniform(0.0, 60.0)

        self.msg.left_arm_outline_angle = random.uniform(0.0, 180.0)
        self.msg.right_arm_outline_angle = random.uniform(0.0, 180.0)

        self.msg.left_arm_midline_angle = random.uniform(0.0, 180.0)
        self.msg.right_arm_midline_angle = random.uniform(0.0, 180.0)

        self.msg.left_shoulder_angle = random.uniform(0.0, 180.0)
        self.msg.right_shoulder_angle = random.uniform(0.0, 180.0)

        self.msg.left_leg_angle = random.uniform(0.0, 90.0)
        self.msg.right_leg_angle = random.uniform(0.0, 90.0)
        self.msg.left_knee_angle = random.uniform(0.0, 135.0)
        self.msg.right_knee_angle = random.uniform(0.0, 135.0)

        self.msg.external_load = random.uniform(0.0, 50.0)
        self.msg.speed = random.uniform(0.0, 5.0)

    def publish_angles(self):
        # Assign random values for demonstration purposes
        self.random_angles()
        self.set_angles()

        # Publish the message
        self.publisher_.publish(self.msg)
        # self.get_logger().info(f'Published ErgoData: {self.msg}')


def main(args=None):
    rclpy.init(args=args)
    ergo_angles_publisher = ErgoAnglesPublisher()
    rclpy.spin(ergo_angles_publisher)

    # Destroy the node and shutdown ROS
    ergo_angles_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
