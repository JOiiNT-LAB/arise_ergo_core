import math
import rclpy
import numpy as np
from rclpy.node import Node
from lib import ergo_lib as erg
from jntlb_fwk_msgs.msg import ErgoData
from geometry_msgs.msg import TransformStamped, Vector3, Transform
from tf2_ros import Buffer, TransformListener, TransformException

def tf_diff(tf1, tf2):
    """
    Subtracts the positions (translations) of two Transform objects
    and returns a Vector3 object containing the difference.
    """
    result = Vector3()
    result.x = tf2.translation.x - tf1.translation.x
    result.y = tf2.translation.y - tf1.translation.y
    result.z = tf2.translation.z - tf1.translation.z

    return result

def tf_position_to_numpy(tf):
    translation = np.array([tf.translation.x, tf.translation.y, tf.translation.z])
    rotation = np.array([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w])
    return translation

class ErgoDataCalculator(Node):

    def __init__(self):
        super().__init__('ergo_data_calculator')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.init_frame_dict()
        self.ergo_data_pub = self.create_publisher(ErgoData, '/ergo_data', 10)

    def init_frame_dict(self):
        # List of frames to fetch
        self.frames = [
            "head_default",
            "torso_default",
            "waist_default",
            "l_shoulder_default",
            "r_shoulder_default",
            "l_elbow_default",
            "r_elbow_default",
            "l_wrist_default",
            "r_wrist_default",
            "l_hip_default",
            "r_hip_default",
            "l_knee_default",
            "r_knee_default",
            "l_ankle_default",
            "r_ankle_default",
        ]

        # Dictionary to store the positions
        self.positions = {frame: np.zeros(3) for frame in self.frames}
        self.ergo_data_msg = ErgoData()
        self.last_pelvis = 0.0
    def timer_callback(self):
        all_valid = True
        for frame in self.frames:
            try:
                transform = self.tf_buffer.lookup_transform("body_default", frame, rclpy.time.Time())
                self.positions[frame] = tf_position_to_numpy(transform.transform)
            except TransformException as ex:
                self.get_logger().warning(f"Could not transform {frame}: {ex}")
                all_valid = False

        if all_valid:
            try:
                self.compute_ergonomic_angles()
                self.ergo_data_pub.publish(self.ergo_data_msg)
                self.get_logger().info("Data published!")
            except ValueError as e:
                self.get_logger().warning(f"Skipping: {e}")
    # def timer_callback(self):
    #     for frame in self.frames:
    #         try:
    #             # Gets the transform relative to the reference frame (e.g. "base_link")
    #             transform = self.tf_buffer.lookup_transform("body_default", frame, rclpy.time.Time())
    #             self.positions[frame] = tf_position_to_numpy(transform.transform)
    #             self.get_logger().info(f"Last valid transform obtained from: {transform.header.frame_id}")

    #             # Compute and publish ergonomic data
    #             self.compute_ergonomic_angles()
    #             self.ergo_data_pub.publish(self.ergo_data_msg)

    #         except TransformException as ex:
    #             self.get_logger().warning(f"Could not transform {frame} to base_link: {ex}")

    def compute_ergonomic_angles(self):
        # Calculate the normals to the human body axes
        nSagittal = (self.positions["r_shoulder_default"] - self.positions["l_shoulder_default"])
        nTransverse = (self.positions["torso_default"] - self.positions["waist_default"])
        nFrontal = np.cross(nSagittal, nTransverse)  

        # Calculate vectors between joints
        vPelvisSpineChest = (self.positions["torso_default"] - self.positions["waist_default"])

        vNeckHead = (self.positions["head_default"] - self.positions["torso_default"]) 
        
        vNeckShoulderLeft = (self.positions["l_shoulder_default"] - self.positions["torso_default"])
        vNeckShoulderRight = (self.positions["r_shoulder_default"] - self.positions["torso_default"])
        
        vShoulderLeftElbowLeft = (self.positions["l_elbow_default"] - self.positions["l_shoulder_default"])
        vShoulderRightElbowRight = (self.positions["r_elbow_default"] - self.positions["r_shoulder_default"])
        
        vElbowLeftWristLeft = (self.positions["l_wrist_default"] - self.positions["l_elbow_default"])
        vElbowRightWristRight = (self.positions["r_wrist_default"] - self.positions["r_elbow_default"])

        # Missing 
        # vWristRightHandRight = (self.positions["r_wrist_default"] - self.positions["r_wrist_default"])
        # vWristLeftHandLeft = (self.positions["HandLeft"] - self.positions["l_wrist_default"])
        
        vShoulderRightShoulderLeft = (self.positions["l_shoulder_default"] - self.positions["r_shoulder_default"])
        vShoulderLeftShoulderRight = (self.positions["r_shoulder_default"] - self.positions["l_shoulder_default"])
        
        vHipLeftHipRight = (self.positions["r_hip_default"] - self.positions["l_hip_default"])
        vShoulderRightWristRight = (self.positions["r_wrist_default"] - self.positions["r_shoulder_default"])
        vShoulderLeftWristLeft = (self.positions["l_wrist_default"] - self.positions["l_shoulder_default"])
        vNeckWristRight = (self.positions["r_wrist_default"] - self.positions["torso_default"])
        vNeckWristLeft = (self.positions["l_wrist_default"] - self.positions["torso_default"])
        vHipKneeRight = (self.positions["r_hip_default"] - self.positions["r_knee_default"])
        vHipKneeLeft = (self.positions["l_hip_default"] - self.positions["l_knee_default"])
        vKneeAnkleRight = (self.positions["r_knee_default"] - self.positions["r_ankle_default"])
        vKneeAnkleLeft = (self.positions["l_knee_default"] - self.positions["l_ankle_default"])

        # Upper arm
        self.ergo_data_msg.left_arm_angle = erg.angle(vShoulderLeftElbowLeft, vPelvisSpineChest)
        self.ergo_data_msg.right_arm_angle = erg.angle(vShoulderRightElbowRight, vPelvisSpineChest)

        # Upper arm abduction
        self.ergo_data_msg.left_arm_abduction_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderLeftElbowLeft, nTransverse),
            vShoulderLeftShoulderRight
        )
        self.ergo_data_msg.right_arm_abduction_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderRightElbowRight, nTransverse),
            vShoulderRightShoulderLeft
        )

        # Shoulder raised
        self.ergo_data_msg.left_shoulder_angle = erg.angle(vNeckShoulderRight, vPelvisSpineChest)
        self.ergo_data_msg.right_shoulder_angle = erg.angle(vNeckShoulderLeft, vPelvisSpineChest)

        # print("left_shoulder_angle: " + str(self.ergo_data_msg.left_shoulder_angle))

        # Lower arm position
        self.ergo_data_msg.left_elbow_angle = erg.angle(vShoulderLeftElbowLeft, vElbowLeftWristLeft)
        self.ergo_data_msg.right_elbow_angle = erg.angle(vShoulderRightElbowRight, vElbowRightWristRight)

        # IF ARM IS WORKING ACROSS MIDLINE OR OUT TO SIDE OF BODY
        # To check whether the arm is working 'out of the body', compute the shoulder-wrist vector, project it onto the transverse plane, compute the angle with the shoulders and draw conclusions
        # To check whether the arm is past the body's midline, compute the spineshoulder-wrist vector, project it onto the transverse plane, compute the angle with the shoulders and draw conclusions
        self.ergo_data_msg.left_arm_outline_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderLeftWristLeft, nTransverse),
            erg.project_vector_on_plane(vShoulderRightShoulderLeft, nTransverse)
        )
        self.ergo_data_msg.left_arm_midline_angle = erg.angle(
            erg.project_vector_on_plane(vNeckWristLeft, nTransverse),
            erg.project_vector_on_plane(vShoulderRightShoulderLeft, nTransverse)
        )
        self.ergo_data_msg.right_arm_outline_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderRightWristRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse)
        )
        self.ergo_data_msg.right_arm_midline_angle = erg.angle(
            erg.project_vector_on_plane(vNeckWristRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse)
        )

        # Wrist position
        self.ergo_data_msg.left_wrist_angle = 0.0 # erg.angle(vWristLeftHandLeft, vElbowLeftWristLeft)
        self.ergo_data_msg.right_wrist_angle = 0.0 # erg.angle(vWristRightHandRight, vElbowRightWristRight)

        # Neck position

        # the value (18.43...) is the angle offset due to the relative
        # position of head_default with respect to torso_default
        self.ergo_data_msg.neck_angle = erg.angle(vPelvisSpineChest, vNeckHead) - 18.434948822922017
        self.ergo_data_msg.neck_frontal_angle = erg.angle(vNeckHead, nFrontal) - 18.434948822922017

        # NEEDS FIXING??
        self.ergo_data_msg.neck_bending_angle = erg.angle(
            erg.project_vector_on_plane(vNeckHead, nSagittal),
            vNeckHead
        )

        # Trunk position
        # nFloor = np.array([0, 1, 0])
        nFloor = np.array([0, 0, 1])
        self.ergo_data_msg.trunk_angle = erg.angle(vPelvisSpineChest, nFloor)
        self.ergo_data_msg.trunk_bending_angle = erg.angle(vShoulderRightShoulderLeft, nFloor)
        self.ergo_data_msg.trunk_twisting_angle = erg.angle(
            erg.project_vector_on_plane(vHipLeftHipRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse)
        )

        # Leg positioin
        self.ergo_data_msg.left_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeLeft)
        self.ergo_data_msg.right_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeRight)

        # Knee angle
        # USELESS FOR RULA COMPUTATION
        self.ergo_data_msg.left_knee_angle = erg.angle(vHipKneeLeft, vKneeAnkleLeft)
        self.ergo_data_msg.right_knee_angle = erg.angle(vHipKneeRight, vKneeAnkleRight)

        # No load
        self.ergo_data_msg.external_load = 0.0

        # hip joint velocity, used to assess whether the subject is moving or still
        PelvisDiff = (self.positions["waist_default"] - self.last_pelvis)

        # Pelvis speed
        self.ergo_data_msg.speed = math.sqrt((PelvisDiff[0] * 1000) ** 2 + (PelvisDiff[2] * 1000) ** 2)

        self.last_pelvis = self.positions["waist_default"]


def main():
    rclpy.init()

    ergo_data_calculator = ErgoDataCalculator()
    rclpy.spin(ergo_data_calculator)

    ergo_data_calculator.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
