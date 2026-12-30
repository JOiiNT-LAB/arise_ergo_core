import numpy as np
from math import sin, cos, radians

from arise_ergo_core.lib.posture_lib import VALIDITY_FIELDS

# Degrees of neck extension still scored as a neutral neck (see compute_step9a).
NECK_EXTENSION_TOLERANCE = 5

# Upper arm abduction (step 1, +1): an arm raised at least this much (deg)...
ABDUCTION_MIN_ELEVATION = 20
# ...pointing more to the side than forward (see compute_step1_arm_abducted).
ABDUCTION_MIN_ANGLE = 135

# Muscle use (steps 6 and 13, +1): a posture held for longer than
# STATIC_POSTURE_DURATION seconds, each of STATIC_POSTURE_ANGLES staying within
# STATIC_POSTURE_TOLERANCE degrees of where it was. Repeated actions (4 times a
# minute or more), the other muscle use case, are not detected.
STATIC_POSTURE_DURATION = 60.0
STATIC_POSTURE_TOLERANCE = 15.0
STATIC_POSTURE_ANGLES = (
    "trunk_angle", "neck_angle",
    "left_arm_angle", "right_arm_angle",
    "left_elbow_angle", "right_elbow_angle",
)


class StaticPosture:
    """Tells whether a body has held its posture long enough to load the muscles."""

    def __init__(self, duration=STATIC_POSTURE_DURATION,
                 tolerance=STATIC_POSTURE_TOLERANCE):
        self.duration = duration
        self.tolerance = tolerance
        self.reference = None
        self.since = None

    def update(self, t, ergo_msg):
        """Feeds the ErgoData taken at time `t` (s); True if the posture is static."""
        angles = np.array([getattr(ergo_msg, name) for name in STATIC_POSTURE_ANGLES])
        if self.reference is None or \
                np.abs(angles - self.reference).max() > self.tolerance:
            self.reference, self.since = angles, t
        return t - self.since > self.duration

TABLE_A = np.array([
    [[[1, 2], [2, 2], [2, 3], [3, 3]],
        [[2, 2], [2, 2], [3, 3], [3, 3]],
        [[2, 3], [3, 3], [3, 3], [4, 4]]],
    [[[2, 3], [3, 3], [3, 4], [4, 4]],
        [[3, 3], [3, 3], [3, 4], [4, 4]],
        [[3, 4], [4, 4], [4, 4], [5, 5]]],
    [[[3, 3], [4, 4], [4, 4], [5, 5]],
        [[3, 4], [4, 4], [4, 4], [5, 5]],
        [[4, 4], [4, 4], [4, 5], [5, 5]]],
    [[[4, 4], [4, 4], [4, 5], [5, 5]],
        [[4, 4], [4, 4], [4, 5], [5, 5]],
        [[4, 4], [4, 5], [5, 5], [6, 6]]],
    [[[5, 5], [5, 5], [5, 6], [6, 7]],
        [[5, 6], [6, 6], [6, 7], [7, 7]],
        [[6, 6], [6, 7], [7, 7], [7, 8]]],
    [[[7, 7], [7, 7], [7, 8], [8, 9]],
        [[8, 8], [8, 8], [8, 9], [9, 9]],
        [[9, 9], [9, 9], [9, 9], [9, 9]]]
])

TABLE_B = np.array([
    [[1, 3], [2, 3], [3, 4], [5, 5], [6, 6], [7, 7]],
    [[2, 3], [2, 3], [4, 5], [5, 5], [6, 7], [7, 7]],
    [[3, 3], [3, 4], [4, 5], [5, 6], [6, 7], [7, 7]],
    [[5, 5], [5, 6], [6, 7], [7, 7], [7, 7], [8, 8]],
    [[7, 7], [7, 7], [7, 8], [8, 8], [8, 8], [8, 8]],
    [[8, 8], [8, 8], [8, 8], [8, 9], [9, 9], [9, 9]]
])

TABLE_C = np.array([
    [1, 2, 3, 3, 4, 5, 5],
    [2, 2, 3, 4, 4, 5, 5],
    [3, 3, 3, 4, 4, 5, 6],
    [3, 3, 3, 4, 5, 6, 6],
    [4, 4, 4, 5, 6, 7, 7],
    [4, 4, 5, 6, 6, 7, 7],
    [5, 5, 6, 6, 7, 7, 7],
    [5, 5, 6, 7, 7, 7, 7]
])

def compute_score(ergo_msg, muscle_use=0):
    """RULA score of an ErgoData; `muscle_use` is 1 for a mainly static
    posture (see StaticPosture), added to the arm and to the neck/trunk scores."""
    from arise_ergo_msgs.msg import RULAScore

    rs_msg = RULAScore()

    # Step 1A left/right to compute UPPER ARM score
    step1a_left = compute_step1a(180 - ergo_msg.left_arm_angle)
    step1a_right = compute_step1a(180 - ergo_msg.right_arm_angle)

    left_abducted = compute_step1_arm_abducted(
        ergo_msg.left_arm_angle, ergo_msg.left_arm_abduction_angle)
    right_abducted = compute_step1_arm_abducted(
        ergo_msg.right_arm_angle, ergo_msg.right_arm_abduction_angle)

    shoulder_left_raise  = compute_step1_shoulder_raised(ergo_msg.left_shoulder_angle)
    shoulder_right_raise = compute_step1_shoulder_raised(ergo_msg.right_shoulder_angle)
    # #######################################################
    # DANIEL: the shoulder_raised variable isn't used
    shouder_raised = min(shoulder_left_raise + shoulder_right_raise, 1)
    # #######################################################

    left_upper_arm_score    = step1a_left + left_abducted + shoulder_left_raise
    right_upper_arm_score   = step1a_right + right_abducted + shoulder_right_raise
    # int upperArmScore = Math.Max(step1aLeft, step1aRight) + abducted + shoulderRaised;
    upper_arm_score         = max(left_upper_arm_score, right_upper_arm_score)

    # Step 2A 
    step2a_left           = compute_step2a(ergo_msg.left_elbow_angle)
    step2a_right          = compute_step2a(ergo_msg.right_elbow_angle)
 
    out_malus_left        = compute_step2out(ergo_msg.left_arm_angle, ergo_msg.left_elbow_angle, ergo_msg.left_arm_outline_angle)
    out_malus_right       = compute_step2out(ergo_msg.right_arm_angle, ergo_msg.right_elbow_angle, ergo_msg.right_arm_outline_angle)

    across_malus_left     = compute_step2across(90 - ergo_msg.left_arm_midline_angle)
    across_malus_right    = compute_step2across(90 - ergo_msg.right_arm_midline_angle)

    # NOT USED
    across_or_outside     = min(out_malus_left + out_malus_right + across_malus_left + across_malus_right, 1)

    left_lower_arm_score  = step2a_left + min(out_malus_left + across_malus_left, 1)
    right_lower_arm_score = step2a_right + min(out_malus_right + across_malus_right, 1)

    # int lowerArmScore = Math.Max(step2aLeft, step2aRight) + acrossOrOutside;
    lower_arm_score       = max(left_lower_arm_score, right_lower_arm_score)

    # Step 3 compute WRISTS score
    step3a_left     = compute_step3a(ergo_msg.left_wrist_angle)     # Left  wrist score 
    step3a_right    = compute_step3a(ergo_msg.right_wrist_angle)    # Right wrist score
    wrist_score     = max(step3a_left, step3a_right)

    # Step4 WRISTS TWIST score
    # TO DO
    wrist_twist_score = 1

    # Step 5: Upper body kinematic score
    posture_score_a = TABLE_A[upper_arm_score - 1][lower_arm_score - 1][wrist_score - 1][wrist_twist_score - 1]

    # Step 6-7-8
    muscle_use_score  = muscle_use
    force_load_score  = int(ergo_msg.external_load)
    wrist_arm_score   = posture_score_a + muscle_use_score + force_load_score

    # Step 9
    # Neck/Trunk/Leg score
    sign_neck       = -1 if ergo_msg.neck_frontal_angle >= 90 else 1
    # step9a          = compute_step9a(sign_neck * (ergo_msg.neck_angle))
    step9a          = compute_step9a(ergo_msg.neck_angle)

    
    # neck_bending_angle is 90 for a head upright in the frontal plane
    neck_bending    = 1 if abs(90 - ergo_msg.neck_bending_angle) >= 9 else 0
    neck_twisted    = 0

    neck_score      = step9a + neck_bending + neck_twisted

    # Step 10
    step10a         = compute_step10a(ergo_msg.trunk_angle)
    trunk_twisted   = 1 if abs(ergo_msg.trunk_twisting_angle) >= 8 else 0
    trunk_bending   = 1 if abs(90 - ergo_msg.trunk_bending_angle) >= 15 else 0 
    trunk_score     = step10a + trunk_bending + trunk_twisted

    ####################################################################################################
    # Step 11
    # to do USER INPUT
    leg_score       = 1
    
    # Step 12
    posture_score_b = TABLE_B[neck_score - 1][trunk_score - 1][leg_score - 1]

    # Step 13
    # muscle score, see step 6
    # Step 14
    # force/load score, see step 7

    # Step 15
    neck_trunk_leg_score = posture_score_b + muscle_use_score # + forceLoadScore;

    # SCORING
    rula_score = int(TABLE_C[min(wrist_arm_score, 8) - 1][min(neck_trunk_leg_score, 7) - 1])


    rs_msg.full             = rula_score
    rs_msg.valid            = all(getattr(ergo_msg, flag) for flag in VALIDITY_FIELDS)
    rs_msg.upper_arm        = upper_arm_score
    rs_msg.lower_arm        = lower_arm_score
    rs_msg.wrist            = wrist_score
    rs_msg.wrist_arm        = int(wrist_arm_score)
    rs_msg.wrist_twist      = wrist_twist_score
    rs_msg.neck             = neck_score
    rs_msg.trunk            = trunk_score
    rs_msg.leg              = leg_score
    rs_msg.neck_trunk_leg   = int(neck_trunk_leg_score) 
    rs_msg.left_upper_arm   = left_upper_arm_score
    rs_msg.right_upper_arm  = right_upper_arm_score
    rs_msg.left_lower_arm   = left_lower_arm_score
    rs_msg.right_lower_arm  = right_lower_arm_score
    rs_msg.left_wrist       = step3a_left     # Left  wrist score
    rs_msg.right_wrist      = step3a_right    # Right wrist score

    return rs_msg

def compute_step1a(angle):
    if angle > 90:
        return 4
    elif angle > 45:
        return 3
    elif angle > 20:
        return 2
    elif angle < -20:
        return 2
    else:
        return 1

def compute_step1_shoulder_raised(angle):
    return 1 if angle >= 97 else 0

def compute_step1_arm_abducted(arm_angle, abduction_angle):
    """1 if the upper arm is raised and points more to the side than forward.

    `arm_angle` is 180 with the arm hanging; `abduction_angle` is the
    horizontal direction of the arm from the line towards the other shoulder:
    90 forward, 180 straight out to the side (ergodata_calculator).
    """
    elevation = 180 - arm_angle
    return 1 if elevation >= ABDUCTION_MIN_ELEVATION and \
        abduction_angle >= ABDUCTION_MIN_ANGLE else 0

def compute_step2a(angle):
    if angle > 100:
        return 2
    elif angle < 60:
        return 2
    else:
        return 1

def compute_step2out(arm_angle, elbow_angle, out_angle):
    # No malus if the arm hangs near the body
    if arm_angle > 140 and elbow_angle < 40:
        return 0
    return 1 if out_angle <= 50 else 0

def compute_step2across(angle):
    return 1 if angle < 0 else 0

def compute_step3a(angle):
    MARGIN = 20
    if angle < (0 + MARGIN):
        return 1
    elif angle < (15 + MARGIN):
        return 2
    else:
        return 3

def compute_step9a(angle):
    # Neck flexion just below zero is measurement noise around the neutral
    # posture, not extension.
    if -NECK_EXTENSION_TOLERANCE < angle < 15:
        return 1
    elif 15 <= angle < 30:
        return 2
    elif angle >= 30:
        return 3
    else:
        return 4

def compute_step10a(angle):
    margin = 10
    if angle < (5 + margin):
        return 1
    elif angle < (20 + margin):
        return 2
    elif angle < 60:
        return 3
    else:
        return 4