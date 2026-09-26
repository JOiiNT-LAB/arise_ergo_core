import math
import rclpy
import numpy as np
from rclpy.node import Node
from lib import ergo_lib as erg
from lib import hri_lib
from hri_ergonomics_msgs.msg import ErgoData
from ergo_pkg_py.body_tracker import BodyTracker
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

# Value of the arm abduction/outline/midline angles when the projected arm (or
# wrist) vector vanishes, i.e. the segment is parallel to the spine (arm hanging
# or straight overhead). 90 degrees means "in the sagittal plane": neither out to
# the side nor across the midline, the same value a forward-reaching arm gets.
NEUTRAL_ARM_PLANE_ANGLE = 90.0

# URDF links looked up for every body; the tf frame of a link is <link>_<body_id>.
LINKS = [
    "head",
    "torso",
    "waist",
    "l_shoulder",
    "r_shoulder",
    "l_elbow",
    "r_elbow",
    "l_wrist",
    "r_wrist",
    "l_hip",
    "r_hip",
    "l_knee",
    "r_knee",
    "l_ankle",
    "r_ankle",
]


class BodyState:
    """Per-body data: last joint positions, output message and publisher."""

    def __init__(self, publisher):
        self.publisher = publisher
        self.positions = {link: np.zeros(3) for link in LINKS}
        self.msg = ErgoData()
        self.stamp = None
        # origin of body_<id> in the fixed reference frame, now and one cycle ago
        self.origin = None
        self.last_origin = None


class ErgoDataCalculator(Node):

    def __init__(self):
        super().__init__('ergo_data_calculator')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Fixed frame the body moves in, used for its speed. body_<id> itself
        # follows the person (REP-155: origin between the hips), so displacements
        # measured inside it are ~0; hri_body_detect parents it to the camera.
        self.declare_parameter('reference_frame', 'camera_link')
        self.bodies = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def _add_body(self, body_id):
        pub = self.create_publisher(
            ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA), 10)
        self.bodies[body_id] = BodyState(pub)

    def _remove_body(self, body_id):
        body = self.bodies.pop(body_id, None)
        if body is not None:
            self.destroy_publisher(body.publisher)

    def timer_callback(self):
        for body_id, body in self.bodies.items():
            if not self.lookup_positions(body_id, body):
                continue
            body.origin = self.lookup_origin(body_id)
            try:
                self.compute_ergonomic_angles(body)
                body.msg.header.stamp = body.stamp
                body.msg.header.frame_id = hri_lib.body_frame(body_id)
                body.publisher.publish(body.msg)
            except ValueError as e:
                self.get_logger().warning(f"Skipping body {body_id}: {e}")

    def lookup_origin(self, body_id):
        """Position of body_<id> in the reference frame, or None if unavailable."""
        reference = self.get_parameter('reference_frame').value
        try:
            transform = self.tf_buffer.lookup_transform(
                reference, hri_lib.body_frame(body_id), rclpy.time.Time())
        except TransformException as ex:
            self.get_logger().warning(
                f"No {reference} -> {hri_lib.body_frame(body_id)} transform, "
                f"speed set to 0: {ex}", throttle_duration_sec=10.0)
            return None
        return tf_position_to_numpy(transform.transform)

    def lookup_positions(self, body_id, body):
        """Fills body.positions from tf; False if any link is not available yet."""
        root = hri_lib.body_frame(body_id)
        for link in LINKS:
            try:
                transform = self.tf_buffer.lookup_transform(
                    root, hri_lib.link_frame(link, body_id), rclpy.time.Time())
                body.positions[link] = tf_position_to_numpy(transform.transform)
                if link == "waist":
                    # time of the skeleton sample, carried down the whole chain
                    body.stamp = transform.header.stamp
            except TransformException as ex:
                self.get_logger().warning(
                    f"Could not transform {link} of body {body_id}: {ex}",
                    throttle_duration_sec=5.0)
                return False
        return True

    def compute_ergonomic_angles(self, body):
        positions = body.positions
        msg = body.msg

        # Calculate the normals to the human body axes
        nSagittal = (positions["r_shoulder"] - positions["l_shoulder"])
        nTransverse = (positions["torso"] - positions["waist"])
        nFrontal = np.cross(nSagittal, nTransverse)  

        # Calculate vectors between joints
        vPelvisSpineChest = (positions["torso"] - positions["waist"])

        vNeckHead = (positions["head"] - positions["torso"]) 
        
        vNeckShoulderLeft = (positions["l_shoulder"] - positions["torso"])
        vNeckShoulderRight = (positions["r_shoulder"] - positions["torso"])
        
        vShoulderLeftElbowLeft = (positions["l_elbow"] - positions["l_shoulder"])
        vShoulderRightElbowRight = (positions["r_elbow"] - positions["r_shoulder"])
        
        vElbowLeftWristLeft = (positions["l_wrist"] - positions["l_elbow"])
        vElbowRightWristRight = (positions["r_wrist"] - positions["r_elbow"])

        # Missing 
        # vWristRightHandRight = (positions["r_wrist"] - positions["r_wrist"])
        # vWristLeftHandLeft = (positions["HandLeft"] - positions["l_wrist"])
        
        vShoulderRightShoulderLeft = (positions["l_shoulder"] - positions["r_shoulder"])
        vShoulderLeftShoulderRight = (positions["r_shoulder"] - positions["l_shoulder"])
        
        vHipLeftHipRight = (positions["r_hip"] - positions["l_hip"])
        vShoulderRightWristRight = (positions["r_wrist"] - positions["r_shoulder"])
        vShoulderLeftWristLeft = (positions["l_wrist"] - positions["l_shoulder"])
        vNeckWristRight = (positions["r_wrist"] - positions["torso"])
        vNeckWristLeft = (positions["l_wrist"] - positions["torso"])
        vHipKneeRight = (positions["r_hip"] - positions["r_knee"])
        vHipKneeLeft = (positions["l_hip"] - positions["l_knee"])
        vKneeAnkleRight = (positions["r_knee"] - positions["r_ankle"])
        vKneeAnkleLeft = (positions["l_knee"] - positions["l_ankle"])

        # Upper arm
        msg.left_arm_angle = erg.angle(vShoulderLeftElbowLeft, vPelvisSpineChest)
        msg.right_arm_angle = erg.angle(vShoulderRightElbowRight, vPelvisSpineChest)

        # Upper arm abduction
        msg.left_arm_abduction_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderLeftElbowLeft, nTransverse),
            vShoulderLeftShoulderRight,
            default=NEUTRAL_ARM_PLANE_ANGLE
        )
        msg.right_arm_abduction_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderRightElbowRight, nTransverse),
            vShoulderRightShoulderLeft,
            default=NEUTRAL_ARM_PLANE_ANGLE
        )

        # Shoulder raised
        msg.left_shoulder_angle = erg.angle(vNeckShoulderRight, vPelvisSpineChest)
        msg.right_shoulder_angle = erg.angle(vNeckShoulderLeft, vPelvisSpineChest)

        # print("left_shoulder_angle: " + str(msg.left_shoulder_angle))

        # Lower arm position
        msg.left_elbow_angle = erg.angle(vShoulderLeftElbowLeft, vElbowLeftWristLeft)
        msg.right_elbow_angle = erg.angle(vShoulderRightElbowRight, vElbowRightWristRight)

        # IF ARM IS WORKING ACROSS MIDLINE OR OUT TO SIDE OF BODY
        # To check whether the arm is working 'out of the body', compute the shoulder-wrist vector, project it onto the transverse plane, compute the angle with the shoulders and draw conclusions
        # To check whether the arm is past the body's midline, compute the spineshoulder-wrist vector, project it onto the transverse plane, compute the angle with the shoulders and draw conclusions
        msg.left_arm_outline_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderLeftWristLeft, nTransverse),
            erg.project_vector_on_plane(vShoulderRightShoulderLeft, nTransverse),
            default=NEUTRAL_ARM_PLANE_ANGLE
        )
        msg.left_arm_midline_angle = erg.angle(
            erg.project_vector_on_plane(vNeckWristLeft, nTransverse),
            erg.project_vector_on_plane(vShoulderRightShoulderLeft, nTransverse),
            default=NEUTRAL_ARM_PLANE_ANGLE
        )
        msg.right_arm_outline_angle = erg.angle(
            erg.project_vector_on_plane(vShoulderRightWristRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse),
            default=NEUTRAL_ARM_PLANE_ANGLE
        )
        msg.right_arm_midline_angle = erg.angle(
            erg.project_vector_on_plane(vNeckWristRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse),
            default=NEUTRAL_ARM_PLANE_ANGLE
        )

        # Wrist position
        msg.left_wrist_angle = 0.0 # erg.angle(vWristLeftHandLeft, vElbowLeftWristLeft)
        msg.right_wrist_angle = 0.0 # erg.angle(vWristRightHandRight, vElbowRightWristRight)

        # Neck position

        # the value (18.43...) is the angle offset due to the relative
        # position of the head link with respect to the torso link
        msg.neck_angle = erg.angle(vPelvisSpineChest, vNeckHead) - 18.434948822922017
        msg.neck_frontal_angle = erg.angle(vNeckHead, nFrontal) - 18.434948822922017

        # NEEDS FIXING??
        msg.neck_bending_angle = erg.angle(
            erg.project_vector_on_plane(vNeckHead, nSagittal),
            vNeckHead
        )

        # Trunk position
        # nFloor = np.array([0, 1, 0])
        nFloor = np.array([0, 0, 1])
        msg.trunk_angle = erg.angle(vPelvisSpineChest, nFloor)
        msg.trunk_bending_angle = erg.angle(vShoulderRightShoulderLeft, nFloor)
        msg.trunk_twisting_angle = erg.angle(
            erg.project_vector_on_plane(vHipLeftHipRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse)
        )

        # Leg positioin
        msg.left_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeLeft)
        msg.right_leg_angle = erg.angle(vPelvisSpineChest, vHipKneeRight)

        # Knee angle
        # USELESS FOR RULA COMPUTATION
        msg.left_knee_angle = erg.angle(vHipKneeLeft, vKneeAnkleLeft)
        msg.right_knee_angle = erg.angle(vHipKneeRight, vKneeAnkleRight)

        # No load
        msg.external_load = 0.0

        # Body speed, used to assess whether the subject is moving or still: how far
        # body_<id> moved in the horizontal (x-y) plane of the reference frame since
        # the previous cycle, in mm per cycle. Zero when the reference frame is
        # unavailable or on the first cycle of a body.
        if body.origin is None or body.last_origin is None:
            msg.speed = 0.0
        else:
            displacement = body.origin - body.last_origin
            msg.speed = math.sqrt((displacement[0] * 1000) ** 2 + (displacement[1] * 1000) ** 2)

        body.last_origin = body.origin


def main():
    rclpy.init()

    ergo_data_calculator = ErgoDataCalculator()
    rclpy.spin(ergo_data_calculator)

    ergo_data_calculator.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
