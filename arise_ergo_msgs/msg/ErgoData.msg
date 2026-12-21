# ROS4HRI style: stamp = time of the skeleton sample the value comes from,
# frame_id = root frame of the body (body_<body_id>).
std_msgs/Header header

float64 left_arm_angle
float64 right_arm_angle
float64 left_arm_abduction_angle
float64 right_arm_abduction_angle
float64 left_elbow_angle
float64 right_elbow_angle
float64 left_wrist_angle
float64 right_wrist_angle

float64 neck_angle
float64 neck_frontal_angle
float64 neck_bending_angle

float64 trunk_angle
float64 trunk_bending_angle
float64 trunk_twisting_angle

float64 left_arm_outline_angle
float64 right_arm_outline_angle

float64 left_arm_midline_angle
float64 right_arm_midline_angle

float64 left_shoulder_angle
float64 right_shoulder_angle

float64 left_leg_angle
float64 right_leg_angle

float64 left_knee_angle
float64 right_knee_angle

float64 external_load
float64 speed

# Which angles are measured (posture_lib.validity). Without a fresh measure from the
# skeleton and the depth (< 2 s) an angle falls back to the body model of
# hri_body_detect (tf), always upright: such a sample looks valid and low-risk.
# Metrics must leave out the samples whose flags are false.
bool trunk_valid        # trunk_angle, trunk_bending_angle
bool neck_valid         # neck_angle, neck_bending_angle
bool left_arm_valid     # left_ angles of posture_lib.ARM_FIELDS
bool right_arm_valid    # right_ angles of posture_lib.ARM_FIELDS
# true in every sample of ergodata_calculator; false only in the last update the
# bridges (orion_bridge, record_publisher) send when the body is lost: out of view
bool in_view

# Test session the sample belongs to (ergodata_calculator's parameter session_id, '' =
# none): validation/session_metrics.py of arise_ergo computes the metrics of one session.
string session_id
