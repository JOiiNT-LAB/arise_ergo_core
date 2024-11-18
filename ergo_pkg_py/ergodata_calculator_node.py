import math
import rclpy
import numpy as np
from rclpy.node import Node
from lib import ergo_lib as erg
from jntlb_fwk_msgs.msg import ErgoData
from geometry_msgs.msg import TransformStamped
from tf2_ros import Buffer, TransformListener, TransformException


class HumanTFListener(Node):

    def __init__(self):
        super().__init__('human_tf_listener')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.init_frame_dict()

    def init_frame_dict(self):
        # Elenco dei frame da ottenere
        self.frames = [
            "head_default",
            "Neck",
            "SpineChest",
            "Pelvis",
            "l_shoulder_default",
            "r_shoulder_default",
            "l_elbow_default",
            "r_elbow_default",
            "l_wrist_default",
            "r_wrist_default",
            "l_wrist_default",
            "r_wrist_default",
            "l_hip_default",
            "r_hip_default",
            "l_knee_default",
            "r_knee_default",
            "l_ankle_default",
            "r_ankle_default",
        ]

        # Dizionario per memorizzare le posizioni
        self.positions = {frame: None for frame in self.frames}
        self.ergo_data_msg = ErgoData()

    def timer_callback(self):
        for frame in self.frames:
            try:
                # Ottiene la trasformazione rispetto al frame di riferimento (ad esempio "base_link")
                transform = self.tf_buffer.lookup_transform("body_default", frame, rclpy.time.Time())
                # position = transform.transform.translation
                self.positions[frame] = transform.transform.translation
                self.get_logger().info(f"Frame {frame}: Position {self.positions[frame]}")
            except TransformException as ex:
                self.get_logger().warning(f"Could not transform {frame} to base_link: {ex}")

def compute_ergonomic_angles(self):

    # Calculate the normals to the human body axes
    nSagittal = self.positions["ShoulderRight"] - self.positions["ShoulderLeft"]
    nTransverse = self.positions["SpineChest"] - self.positions["Pelvis"]
    nFrontal = np.cross(nSagittal, nTransverse)  

    # Calculate vectors between joints
    vPelvisSpineChest = self.positions["Neck"] - self.positions["Pelvis"]
    vNeckHead = self.positions["Head"] - self.positions["Neck"]
    vNeckShoulderRight = self.positions["ShoulderRight"] - self.positions["Neck"]
    vShoulderRightElbowRight = self.positions["ElbowRight"] - self.positions["ShoulderRight"]
    vElbowRightWristRight = self.positions["HandRight"] - self.positions["ElbowRight"]
    vNeckShoulderLeft = self.positions["ShoulderLeft"] - self.positions["Neck"]
    vShoulderLeftElbowLeft = self.positions["ElbowLeft"] - self.positions["ShoulderLeft"]
    vElbowLeftWristLeft = self.positions["WristLeft"] - self.positions["ElbowLeft"]
    vWristRightHandRight = self.positions["HandRight"] - self.positions["WristRight"]
    vWristLeftHandLeft = self.positions["HandLeft"] - self.positions["WristLeft"]
    vShoulderRightShoulderLeft = self.positions["ShoulderLeft"] - self.positions["ShoulderRight"]
    vShoulderLeftShoulderRight = self.positions["ShoulderRight"] - self.positions["ShoulderLeft"]
    vHipLeftHipRight = self.positions["HipRight"] - self.positions["HipLeft"]
    vShoulderRightWristRight = self.positions["WristRight"] - self.positions["ShoulderRight"]
    vShoulderLeftWristLeft = self.positions["WristLeft"] - self.positions["ShoulderLeft"]
    vNeckWristRight = self.positions["WristRight"] - self.positions["Neck"]
    vNeckWristLeft = self.positions["WristLeft"] - self.positions["Neck"]
    vHipKneeRight = self.positions["HipRight"] - self.positions["KneeRight"]
    vHipKneeLeft = self.positions["HipLeft"] - self.positions["KneeLeft"]
    vKneeAnkleRight = self.positions["KneeRight"] - self.positions["AnkleRight"]
    vKneeAnkleLeft = self.positions["KneeLeft"] - self.positions["AnkleLeft"]

    # Upper arm
    self.ergo_data_msg.left_arm_angle = erg.angle(vShoulderLeftElbowLeft, vPelvisSpineChest)
    self.ergo_data_msg.right_arm_angle = erg.angle(vShoulderRightElbowRight, vPelvisSpineChest)

    # Upper arm abduction
    self.ergo_data_msg.left_arm_abduction_angle = erg.angle(
        erg.project_vector_on_plane(vShoulderLeftElbowLeft, nTransverse),
        vShoulderRightShoulderLeft
    )
    self.ergo_data_msg.right_arm_abduction_angle = erg.angle(
        erg.project_vector_on_plane(vShoulderRightElbowRight, nTransverse),
        vShoulderRightShoulderLeft
    )

    # Shoulder raised
    self.ergo_data_msg.left_shoulder_angle = erg.angle(vNeckShoulderRight, vPelvisSpineChest)
    self.ergo_data_msg.right_shoulder_angle = erg.angle(vNeckShoulderLeft, vPelvisSpineChest)

    # Lower arm position
    self.ergo_data_msg.left_elbow_angle = erg.angle(vShoulderLeftElbowLeft, vElbowLeftWristLeft)
    self.ergo_data_msg.right_elbow_angle = erg.angle(vShoulderRightElbowRight, vElbowRightWristRight)

    # IF ARM IS WORKING ACROSS MIDLINE OR OUT TO SIDE OF BODY
    #Per vedere se sto lavorando 'out of the body' calcolo vettore spalla-polso, lo proietto sul piano trasverso, calcolo angolo con spalle e traggo le conclusioni
    #Per vedere se sono oltre la linea mediana del corpo calcolo vettore spineshoulder - polso, proietto sul piano trasverso, calcolo angolo con spalle e traggo le conclusioni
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
    self.ergo_data_msg.left_wrist_angle = erg.angle(vWristLeftHandLeft, vElbowLeftWristLeft)
    self.ergo_data_msg.right_wrist_angle = erg.angle(vWristRightHandRight, vElbowRightWristRight)

    # Neck position
    self.ergo_data_msg.neck_angle = erg.angle(vPelvisSpineChest, vNeckHead)
    self.ergo_data_msg.neck_frontal_angle = erg.angle(vNeckHead, nFrontal)
    self.ergo_data_msg.neck_bending_angle = erg.angle(
        erg.project_vector_on_plane(vNeckHead, nSagittal),
        vNeckHead
    )

    # Trunk position
    nFloor = np.array([0, 1, 0])
    self.ergo_data_msg.trunk_angle = erg.angle(vPelvisSpineChest, nFloor)
    self.ergo_data_msg.trunk_bending_angle = erg.angle(vShoulderRightShoulderLeft, nFloor)
    self.ergo_data_msg.trunk_twisting_angle = erg.angle(
        erg.project_vector_on_plane(vHipLeftHipRight, nTransverse),
        erg.project_vector_on_plane(vShoulderRightShoulderLeft, nTransverse)
    )

    # Leg positioin
    self.ergo_data_msg.left_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeLeft)
    self.ergo_data_msg.right_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeRight)

    # Knee angle
    self.ergo_data_msg.left_knee_angle = erg.angle(vHipKneeLeft, vKneeAnkleLeft)
    self.ergo_data_msg.right_knee_angle = erg.angle(vHipKneeRight, vKneeAnkleRight)

    # No load
    self.ergo_data_msg.external_load = 0

    # velocit� hip joint per valutare se si � in movimento o si � fermi
    PelvisDiff = self.positions["Pelvis"] - PelvisPrecedente

    # Pelvis speed
    self.ergo_data_msg.speed = math.sqrt((PelvisDiff[0] * 1000) ** 2 + (PelvisDiff[2] * 1000) ** 2)
    PelvisPrecedente = self.positions["Pelvis"]

def main():
    rclpy.init()

    human_tf_listener_node = HumanTFListener()
    rclpy.spin(human_tf_listener_node)

    human_tf_listener_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
