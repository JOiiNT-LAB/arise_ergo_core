import rclpy
from lib import rula_lib as rl
from rclpy.node import Node
from jntlb_fwk_msgs.msg import ErgoData,RULAScore  # Import the ErgoData message


class RulaCalculator(Node):

    def __init__(self):
        super().__init__('ergo_data_subscriber')
        
        # Create a subscriber for the ErgoData message
        self.subscription = self.create_subscription(
            ErgoData,  # Message type
            '/ergo_data',  # Topic name (make sure this is the correct topic)
            self.ergo_data_callback,  # The callback function to call when a message arrives
            10  # Queue size
        )
        self.subscription  # Needed to prevent the subscriber from being optimized out by garbage collection

        # Create a publisher for the RULAScore message
        self.rula_score_pub = self.create_publisher(
            RULAScore,  # Message type
            'rula_score',  # Topic name (choose an appropriate topic for publishing)
            10  # Queue size
        )

        self.rula_score_msg = RULAScore()

    def ergo_data_callback(self, msg):
        # This function will be called when an ErgoData message arrives
        self.get_logger().info(f'Received ErgoData: {msg}')  # Log the received message

        self.rula_score_msg = rl.compute_score(msg)
        # self.print_rula_score()

        self.rula_score_pub.publish(self.rula_score_msg)

    def print_rula_score(self):
        print("# RULAScore.msg\n")
        print(f"full: {self.rula_score_msg.full}")
    
        print("\n# Neck and Trunk Scores")
        print(f"neck: {self.rula_score_msg.neck}")
        print(f"trunk: {self.rula_score_msg.trunk}")
        print(f"neck_trunk_leg: {self.rula_score_msg.neck_trunk_leg}")
        
        print("\n# Upper Arm Scores")
        print(f"left_upper_arm: {self.rula_score_msg.left_upper_arm}")
        print(f"right_upper_arm: {self.rula_score_msg.right_upper_arm}")
        print(f"upper_arm: {self.rula_score_msg.upper_arm}")
        
        print("\n# Lower Arm Scores")
        print(f"left_lower_arm: {self.rula_score_msg.left_lower_arm}")
        print(f"right_lower_arm: {self.rula_score_msg.right_lower_arm}")
        print(f"lower_arm: {self.rula_score_msg.lower_arm}")
        
        print("\n# Wrist Scores")
        print(f"left_wrist: {self.rula_score_msg.left_wrist}")
        print(f"right_wrist: {self.rula_score_msg.right_wrist}")
        print(f"wrist: {self.rula_score_msg.wrist}")
        print(f"wrist_arm: {self.rula_score_msg.wrist_arm}")
        print(f"wrist_twist: {self.rula_score_msg.wrist_twist}")
        
        print("\n# Leg Score")
        print(f"leg: {self.rula_score_msg.leg}")

def main(args=None):
    rclpy.init(args=args)

    rula_computation_node = RulaCalculator()  # Ensure you use the correct class name
    rclpy.spin(rula_computation_node)

    rula_computation_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
