import math
import os
from collections import deque
from datetime import datetime
import rclpy
import numpy as np
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from arise_ergo_core.lib import ergo_lib as erg
from arise_ergo_core.lib import hri_lib
from arise_ergo_core.lib import posture_lib as pl
from arise_ergo_msgs.msg import ErgoData
from hri_msgs.msg import Skeleton2D
from sensor_msgs.msg import CameraInfo, Image
from std_srvs.srv import Trigger
from arise_ergo_core.body_tracker import BodyTracker
from geometry_msgs.msg import TransformStamped, Vector3, Transform
from tf2_ros import Buffer, TransformListener, TransformException

# A measured posture older than this is not used: the angles fall back to
# those of the body URDF of hri_body_detect (upright trunk and neck, arms from
# its inverse kinematics).
POSTURE_TIMEOUT = rclpy.duration.Duration(seconds=pl.MEASURE_HOLD)
# Depth images kept to pair each skeleton with the depth taken at its time.
DEPTH_QUEUE_SIZE = 10
# A depth image further than this (s) from the skeleton is not of that moment: the depth
# stream has stopped or lags, and the posture is not measured.
MAX_DEPTH_AGE = 0.2
# Supported depth encodings: pixel type and scale to metres.
DEPTH_ENCODINGS = {
    "16UC1": (np.uint16, 0.001),
    "mono16": (np.uint16, 0.001),
    "32FC1": (np.float32, 1.0),
}


def stamp_to_sec(stamp):
    return stamp.sec + stamp.nanosec * 1e-9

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

def tf_z_axis(tf):
    """z axis of the child frame of a Transform, expressed in its parent frame."""
    x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
    return np.array([2 * (x * z + w * y), 2 * (y * z - w * x), 1 - 2 * (x * x + y * y)])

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
        # axis of the head (z of p_head_<id>) in the torso_<id> frame, if known
        self.head_up = None
        self.msg = ErgoData()
        self.stamp = None
        # stamp of the last sample published: tf keeps answering "latest" with the
        # last skeleton when the detector stops seeing the person, so a sample whose
        # stamp did not change is the same pose again, not a new measurement
        self.published_stamp = None
        # origin of body_<id> in the fixed reference frame, now and one cycle ago
        self.origin = None
        self.last_origin = None
        # trunk and neck measured from skeleton2d and the depth image (see
        # posture_lib): smoothed, minus the neutral posture reference, and when
        # it was taken; `neutral` calibrates the reference while there is none
        self.skeleton_sub = None
        self.smoother = pl.PostureSmoother()
        self.neutral = pl.NeutralPosture()
        self.posture = None
        self.posture_time = None
        # arm angles (posture_lib.ARM_FIELDS) measured likewise, smoothed
        self.arm_smoother = pl.PostureSmoother(len(pl.ARM_FIELDS))
        self.arms = None


class ErgoDataCalculator(Node):

    def __init__(self):
        super().__init__('ergo_data_calculator')
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        # Fixed frame the body moves in, used for its speed. body_<id> itself
        # follows the person (REP-155: origin between the hips), so displacements
        # measured inside it are ~0; hri_body_detect parents it to the camera.
        self.declare_parameter('reference_frame', 'camera_link')
        # Neutral posture reference (see posture_lib.save_reference): loaded at
        # start; if missing, taken from the first person standing still and saved.
        self.declare_parameter('posture_reference_file', '')
        # True when the tf skeleton is itself the measure (fake_body_publisher): every
        # angle is then valid. False with hri_body_detect, whose body model is always
        # upright: only the angles measured from skeleton2d and the depth are valid.
        self.declare_parameter('posture_from_tf', False)
        # Test session written in every sample (ErgoData.session_id), e.g. operator and
        # task; it can change at run time: ros2 param set /ergodata_calculator session_id x
        self.declare_parameter('session_id', '')
        self.reference = self.load_reference()

        # Depth image aligned to the color image the skeletons are detected in.
        self.depth_images = deque(maxlen=DEPTH_QUEUE_SIZE)
        self.depth_k = None
        # A lambda, not deque.append itself: Jazzy's rclpy inspects the callback's
        # signature, and a builtin method has none (ValueError at start-up).
        self.create_subscription(
            Image, 'depth_image', lambda msg: self.depth_images.append(msg),
            qos_profile_sensor_data)
        self.create_subscription(
            CameraInfo, 'depth_info', self.on_depth_info, qos_profile_sensor_data)
        self.create_service(Trigger, '~/recalibrate_posture', self.recalibrate_posture)

        self.bodies = {}
        self.tracker = BodyTracker(self, self._add_body, self._remove_body)
        self.timer = self.create_timer(0.1, self.timer_callback)

    def _add_body(self, body_id):
        pub = self.create_publisher(
            ErgoData, hri_lib.body_topic(body_id, hri_lib.ERGO_DATA), 10)
        body = BodyState(pub)
        body.skeleton_sub = self.create_subscription(
            Skeleton2D, hri_lib.body_topic(body_id, "skeleton2d"),
            lambda msg: self.on_skeleton(body_id, msg), 1)
        self.bodies[body_id] = body

    def _remove_body(self, body_id):
        body = self.bodies.pop(body_id, None)
        if body is not None:
            self.destroy_publisher(body.publisher)
            self.destroy_subscription(body.skeleton_sub)

    def on_depth_info(self, msg):
        self.depth_k = list(msg.k)

    def depth_at_time(self, stamp):
        """(depth image as an array, scale to metres) closest in time to `stamp`, or None."""
        if not self.depth_images:
            return None
        t = stamp_to_sec(stamp)
        msg = min(self.depth_images, key=lambda m: abs(stamp_to_sec(m.header.stamp) - t))
        if abs(stamp_to_sec(msg.header.stamp) - t) > MAX_DEPTH_AGE:
            return None
        if msg.encoding not in DEPTH_ENCODINGS:
            self.get_logger().warning(
                f"Unsupported depth encoding {msg.encoding}",
                throttle_duration_sec=10.0)
            return None
        dtype, scale = DEPTH_ENCODINGS[msg.encoding]
        dtype = np.dtype(dtype).newbyteorder('>' if msg.is_bigendian else '<')
        image = np.frombuffer(msg.data, dtype=dtype).reshape(
            msg.height, msg.step // dtype.itemsize)[:, :msg.width]
        return image, scale

    def on_skeleton(self, body_id, msg):
        """Measures the trunk and neck of a body from its 2D skeleton and the depth."""
        body = self.bodies.get(body_id)
        depth = self.depth_at_time(msg.header.stamp)
        if body is None or depth is None or self.depth_k is None:
            if body is not None:
                self.get_logger().warning(
                    "No depth image of this moment, or no depth camera info: trunk and neck not measured",
                    throttle_duration_sec=10.0)
            return
        points = pl.skeleton_points(
            [(p.x, p.y, p.c) for p in msg.skeleton], depth[0], self.depth_k, depth[1])
        if points is None:
            self.get_logger().warning(
                f"Body {body_id}: hips or shoulders not visible, trunk and neck "
                "not measured", throttle_duration_sec=10.0)
            return
        measured = pl.compute_posture(points)
        t = stamp_to_sec(msg.header.stamp)
        arms = pl.compute_arm_angles(points)
        if np.isnan(measured[pl.TRUNK_FLEXION]):
            arms[:] = np.nan  # relative to a trunk that is not measured
        body.arms = body.arm_smoother(t, arms)
        body.posture_time = self.get_clock().now()
        if self.reference is None:
            if not body.neutral.add(t, measured):
                self.get_logger().info(
                    "No posture reference yet: trunk and neck are measured once a "
                    "person has stood still, upright and facing the camera, for "
                    f"{pl.CALIBRATION_DURATION:.0f} s", throttle_duration_sec=5.0)
                return
            self.set_reference(body.neutral.value, body_id)
        body.posture = body.smoother(t, pl.relative_posture(measured, self.reference))

    def load_reference(self):
        path = self.get_parameter('posture_reference_file').value
        if not path:
            return None
        try:
            reference = pl.load_reference(path)
        except ValueError as e:
            self.get_logger().error(f"Posture reference ignored: {e}")
            return None
        if reference is not None:
            self.get_logger().info(
                f"Posture reference loaded from {path}: {reference.tolist()}")
        return reference

    def set_reference(self, reference, body_id):
        """Uses (and saves) the neutral posture of `body_id` as the reference."""
        self.reference = reference
        for body in self.bodies.values():
            body.neutral.reset()
        message = (f"Posture reference taken from body {body_id}: "
                   f"{np.round(reference, 1).tolist()} (trunk flexion, trunk side "
                   "bending, neck flexion, neck side bending)")
        path = self.get_parameter('posture_reference_file').value
        if path:
            try:
                pl.save_reference(path, reference, body=body_id,
                                  date=datetime.now().isoformat(timespec='seconds'))
                message += f", saved to {path}"
            except OSError as e:
                message += f", NOT saved to {path}: {e}"
        self.get_logger().info(message)

    def recalibrate_posture(self, request, response):
        """Drops the posture reference: the next person standing still sets it."""
        self.reference = None
        for body in self.bodies.values():
            body.neutral.reset()
            body.posture = None
        path = self.get_parameter('posture_reference_file').value
        if path and os.path.exists(path):
            os.remove(path)
        response.success = True
        response.message = (
            "Posture reference dropped: the next person standing still, upright and "
            "facing the camera sets the new one")
        self.get_logger().info(response.message)
        return response

    def timer_callback(self):
        for body_id, body in self.bodies.items():
            if not self.lookup_positions(body_id, body):
                continue
            stamp = (body.stamp.sec, body.stamp.nanosec)
            if stamp == body.published_stamp:
                continue
            body.origin = self.lookup_origin(body_id)
            try:
                self.compute_ergonomic_angles(body)
                body.msg.header.stamp = body.stamp
                body.msg.header.frame_id = hri_lib.body_frame(body_id)
                body.publisher.publish(body.msg)
                body.published_stamp = stamp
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
        """Fills body.positions from tf; False if any link is not available yet.

        All links are read at one instant. Reading each at "latest" could mix two
        skeleton samples when the timer fires while a sample is half received,
        and at a change of posture give a pose the person never had.
        """
        root = hri_lib.body_frame(body_id)
        transforms = self._lookup_links(body_id, root, rclpy.time.Time())
        if transforms is None:
            return False
        # Static links carry stamp 0: they are valid at any time.
        stamps = {stamp_to_sec(t.header.stamp) for t in transforms.values()} - {0.0}
        if len(stamps) > 1:
            oldest = min(transforms.values(),
                         key=lambda t: stamp_to_sec(t.header.stamp) or float('inf'))
            instant = rclpy.time.Time.from_msg(oldest.header.stamp)
            transforms = self._lookup_links(body_id, root, instant)
            if transforms is None:
                return False
        else:
            instant = rclpy.time.Time()
        for link, transform in transforms.items():
            body.positions[link] = tf_position_to_numpy(transform.transform)
        # time of the skeleton sample, carried down the whole chain
        body.stamp = transforms["waist"].header.stamp
        # The head orientation of the URDF (p_head link); None without it (the
        # test fixture publishes only LINKS).
        try:
            transform = self.tf_buffer.lookup_transform(
                hri_lib.link_frame("torso", body_id),
                hri_lib.link_frame("p_head", body_id),
                instant)
            body.head_up = tf_z_axis(transform.transform)
        except TransformException:
            body.head_up = None
        return True

    def _lookup_links(self, body_id, root, instant):
        """root -> link transforms of every link at instant, or None if one is missing."""
        transforms = {}
        for link in LINKS:
            try:
                transforms[link] = self.tf_buffer.lookup_transform(
                    root, hri_lib.link_frame(link, body_id), instant)
            except TransformException as ex:
                self.get_logger().warning(
                    f"Could not transform {link} of body {body_id}: {ex}",
                    throttle_duration_sec=5.0)
                return None
        return transforms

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

        # the value (18.43...) is the angle offset due to the relative
        # position of the head link with respect to the torso link
        msg.neck_frontal_angle = erg.angle(vNeckHead, nFrontal) - 18.434948822922017

        # Neck position: flexion positive forward and negative in extension; the
        # side bending angle is 90 for a head upright in the frontal plane.
        if body.head_up is not None:
            # from the head axis in the torso frame (x forward, y left, z up)
            msg.neck_angle = math.degrees(math.atan2(body.head_up[0], body.head_up[2]))
            msg.neck_bending_angle = erg.angle(body.head_up, np.array([0.0, 1.0, 0.0]))
        else:
            # no head orientation (test fixture): from the head and torso links
            msg.neck_angle = erg.angle(vPelvisSpineChest, vNeckHead) - 18.434948822922017
            msg.neck_bending_angle = erg.angle(vNeckHead, nSagittal)

        # Trunk position
        # nFloor = np.array([0, 1, 0])
        nFloor = np.array([0, 0, 1])
        msg.trunk_angle = erg.angle(vPelvisSpineChest, nFloor)
        msg.trunk_bending_angle = erg.angle(vShoulderRightShoulderLeft, nFloor)
        msg.trunk_twisting_angle = erg.angle(
            erg.project_vector_on_plane(vHipLeftHipRight, nTransverse),
            erg.project_vector_on_plane(vShoulderLeftShoulderRight, nTransverse)
        )

        # The URDF of hri_body_detect is always upright and its arms come from
        # inverse kinematics of a fixed-size body: use the angles measured from
        # the skeleton and the depth image when available.
        fresh = body.posture_time is not None and \
            self.get_clock().now() - body.posture_time < POSTURE_TIMEOUT
        if fresh:
            for field, angle in zip(pl.ARM_FIELDS, body.arms):
                if not math.isnan(angle):
                    setattr(msg, field, float(angle))
        if body.posture is not None and fresh:
            posture = body.posture
            if not math.isnan(posture[pl.TRUNK_FLEXION]):
                msg.trunk_angle = abs(posture[pl.TRUNK_FLEXION])
                msg.trunk_bending_angle = 90.0 - posture[pl.TRUNK_SIDE_BENDING]
            if not math.isnan(posture[pl.NECK_FLEXION]):
                msg.neck_angle = posture[pl.NECK_FLEXION]
                msg.neck_bending_angle = 90.0 - posture[pl.NECK_SIDE_BENDING]

        # Which of the angles above are measured, not the upright fallback.
        if self.get_parameter('posture_from_tf').value:
            flags = dict.fromkeys(pl.VALIDITY_FIELDS, True)
        else:
            flags = pl.validity(body.posture, body.arms, fresh)
        for field, valid in flags.items():
            setattr(msg, field, valid)
        msg.in_view = True
        msg.session_id = self.get_parameter('session_id').value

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
    try:
        rclpy.spin(ergo_data_calculator)
    except KeyboardInterrupt:
        pass
    finally:
        ergo_data_calculator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()
