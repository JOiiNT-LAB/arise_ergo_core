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
    Sottrae le posizioni (translations) di due oggetti Transform
    e restituisce un oggetto Vector3 contenente la differenza.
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
        self.positions = {frame: np.zeros(3) for frame in self.frames} 
        self.ergo_data_msg = ErgoData()
        self.last_pelvis = 0.0

    def timer_callback(self):
        for frame in self.frames:
            try:
                # Ottiene la trasformazione rispetto al frame di riferimento (ad esempio "base_link")
                transform = self.tf_buffer.lookup_transform("body_default", "head_default", rclpy.time.Time())
                # position = transform.transform.translation
                self.positions[frame] = tf_position_to_numpy(transform.transform)
                # self.get_logger().info(f"Frame {frame}: Position {self.positions[frame]}")

            except TransformException as ex:
                self.get_logger().warning(f"Could not transform {frame} to base_link: {ex}")



def compute_ergonomic_angles(self):

    # Calculate the normals to the human body axes
    nSagittal = tf_diff(self.positions["ShoulderRight"] - self.positions["ShoulderLeft"])
    nTransverse = tf_diff(self.positions["SpineChest"] - self.positions["Pelvis"])
    nFrontal = np.cross(nSagittal, nTransverse)  

    # Calculate vectors between joints
    # vPelvisSpineChest = tf_diff(self.positions["Neck"] - self.positions["Pelvis"])
    # vNeckHead = tf_diff(self.positions["Head"] - self.positions["Neck"])
    # vNeckShoulderRight = tf_diff(self.positions["ShoulderRight"] - self.positions["Neck"])
    # vShoulderRightElbowRight = tf_diff(self.positions["ElbowRight"] - self.positions["ShoulderRight"])
    # vElbowRightWristRight = tf_diff(self.positions["HandRight"] - self.positions["ElbowRight"])
    # vNeckShoulderLeft = tf_diff(self.positions["ShoulderLeft"] - self.positions["Neck"])
    # vShoulderLeftElbowLeft = tf_diff(self.positions["ElbowLeft"] - self.positions["ShoulderLeft"])
    # vElbowLeftWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["ElbowLeft"])
    # vWristRightHandRight = tf_diff(self.positions["HandRight"] - self.positions["WristRight"])
    # vWristLeftHandLeft = tf_diff(self.positions["HandLeft"] - self.positions["WristLeft"])
    # vShoulderRightShoulderLeft = tf_diff(self.positions["ShoulderLeft"] - self.positions["ShoulderRight"])
    # vShoulderLeftShoulderRight = tf_diff(self.positions["ShoulderRight"] - self.positions["ShoulderLeft"])
    # vHipLeftHipRight = tf_diff(self.positions["HipRight"] - self.positions["HipLeft"])
    # vShoulderRightWristRight = tf_diff(self.positions["WristRight"] - self.positions["ShoulderRight"])
    # vShoulderLeftWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["ShoulderLeft"])
    # vNeckWristRight = tf_diff(self.positions["WristRight"] - self.positions["Neck"])
    # vNeckWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["Neck"])
    # vHipKneeRight = tf_diff(self.positions["HipRight"] - self.positions["KneeRight"])
    # vHipKneeLeft = tf_diff(self.positions["HipLeft"] - self.positions["KneeLeft"])
    # vKneeAnkleRight = tf_diff(self.positions["KneeRight"] - self.positions["AnkleRight"])
    # vKneeAnkleLeft = tf_diff(self.positions["KneeLeft"] - self.positions["AnkleLeft"])


    # vPelvisSpineChest = tf_diff(self.positions["Neck"] - self.positions["Pelvis"])
    # vNeckHead = tf_diff(self.positions["Head"] - self.positions["Neck"])
    # vNeckShoulderRight = tf_diff(self.positions["ShoulderRight"] - self.positions["Neck"])
    # vShoulderRightElbowRight = tf_diff(self.positions["ElbowRight"] - self.positions["ShoulderRight"])
    # vElbowRightWristRight = tf_diff(self.positions["HandRight"] - self.positions["ElbowRight"])
    # vNeckShoulderLeft = tf_diff(self.positions["ShoulderLeft"] - self.positions["Neck"])
    # vShoulderLeftElbowLeft = tf_diff(self.positions["ElbowLeft"] - self.positions["ShoulderLeft"])
    # vElbowLeftWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["ElbowLeft"])
    # vWristRightHandRight = tf_diff(self.positions["HandRight"] - self.positions["WristRight"])
    # vWristLeftHandLeft = tf_diff(self.positions["HandLeft"] - self.positions["WristLeft"])
    # vShoulderRightShoulderLeft = tf_diff(self.positions["ShoulderLeft"] - self.positions["ShoulderRight"])
    # vShoulderLeftShoulderRight = tf_diff(self.positions["ShoulderRight"] - self.positions["ShoulderLeft"])
    # vHipLeftHipRight = tf_diff(self.positions["HipRight"] - self.positions["HipLeft"])
    # vShoulderRightWristRight = tf_diff(self.positions["WristRight"] - self.positions["ShoulderRight"])
    # vShoulderLeftWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["ShoulderLeft"])
    # vNeckWristRight = tf_diff(self.positions["WristRight"] - self.positions["Neck"])
    # vNeckWristLeft = tf_diff(self.positions["WristLeft"] - self.positions["Neck"])
    # vHipKneeRight = tf_diff(self.positions["HipRight"] - self.positions["KneeRight"])
    # vHipKneeLeft = tf_diff(self.positions["HipLeft"] - self.positions["KneeLeft"])
    # vKneeAnkleRight = tf_diff(self.positions["KneeRight"] - self.positions["AnkleRight"])
    # vKneeAnkleLeft = tf_diff(self.positions["KneeLeft"] - self.positions["AnkleLeft"])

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
    PelvisDiff = tf_diff(self.positions["Pelvis"] - self.last_pelvis)

    # Pelvis speed
    self.ergo_data_msg.speed = math.sqrt((PelvisDiff[0] * 1000) ** 2 + (PelvisDiff[2] * 1000) ** 2)
    self.last_pelvis = self.positions["Pelvis"]

def main():
    rclpy.init()

    human_tf_listener_node = HumanTFListener()
    rclpy.spin(human_tf_listener_node)

    human_tf_listener_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
