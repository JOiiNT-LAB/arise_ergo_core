# REBA (Rapid Entire Body Assessment) scoring, following the tables published in
# Hignett, S. & McAtamney, L. (2000), "Rapid Entire Body Assessment (REBA)",
# Applied Ergonomics 31(2), 201-205.
#
# IMPORTANT: TABLE_A/TABLE_B/TABLE_C below were transcribed from the published
# worksheet, not re-derived from the paper's underlying methodology. Before
# trusting this node's scores for real occupational risk decisions, have
# someone with ergonomics domain expertise cross-check these tables (and the
# angle-to-position breakpoints below) against the official REBA worksheet.
#
# Coupling (grip quality) and the activity score are not observable from a
# single vision frame, so they default to "good"/"none" (see compute_score) -
# same spirit as rula_lib.py's leg_score/muscle_use_score TO DO placeholders.

import numpy as np

from arise_ergo_core.lib import rula_lib as rl

TABLE_A = np.array([
    # Neck = 1
    [[1, 2, 3, 4],
     [2, 3, 4, 5],
     [2, 4, 5, 6],
     [3, 5, 6, 7],
     [4, 6, 7, 8]],
    # Neck = 2
    [[1, 2, 3, 4],
     [3, 4, 5, 6],
     [3, 5, 6, 7],
     [4, 6, 7, 8],
     [5, 7, 8, 9]],
    # Neck = 3
    [[3, 3, 5, 6],
     [4, 5, 6, 7],
     [5, 6, 7, 8],
     [6, 7, 8, 9],
     [7, 8, 9, 9]],
])

TABLE_B = np.array([
    # Upper arm = 1
    [[1, 2, 2], [1, 2, 3]],
    # Upper arm = 2
    [[1, 2, 3], [2, 3, 4]],
    # Upper arm = 3
    [[3, 4, 5], [4, 5, 5]],
    # Upper arm = 4
    [[4, 5, 5], [5, 6, 7]],
    # Upper arm = 5
    [[6, 7, 8], [7, 8, 8]],
    # Upper arm = 6
    [[7, 8, 8], [8, 9, 9]],
])

TABLE_C = np.array([
    [1, 1, 1, 2, 3, 3, 4, 5, 6, 7, 7, 7],
    [1, 2, 2, 3, 4, 4, 5, 6, 6, 7, 7, 8],
    [2, 3, 3, 3, 4, 5, 6, 7, 7, 8, 8, 8],
    [3, 4, 4, 4, 5, 6, 7, 8, 8, 9, 9, 9],
    [4, 4, 4, 5, 6, 7, 8, 8, 9, 9, 9, 9],
    [6, 6, 6, 7, 8, 8, 9, 9, 10, 10, 10, 10],
    [7, 7, 7, 8, 9, 9, 9, 10, 10, 11, 11, 11],
    [8, 8, 8, 9, 10, 10, 10, 10, 10, 11, 11, 11],
    [9, 9, 9, 10, 10, 10, 11, 11, 11, 12, 12, 12],
    [10, 10, 10, 11, 11, 11, 11, 12, 12, 12, 12, 12],
    [11, 11, 11, 11, 12, 12, 12, 12, 12, 12, 12, 12],
    [12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12, 12],
])


def compute_neck_position(angle):
    if -rl.NECK_EXTENSION_TOLERANCE < angle <= 20:
        return 1
    return 2  # extension (negative) or >20 deg flexion


def compute_neck_score(angle, bending_angle):
    position = compute_neck_position(angle)
    twisted_or_bent = 1 if abs(90 - bending_angle) >= 9 else 0
    return min(position + twisted_or_bent, 3)


def compute_trunk_position(angle):
    if abs(angle) < 5:
        return 1
    elif angle < 20:
        return 2
    elif angle < 60:
        return 3
    else:
        return 4


def compute_trunk_score(angle, bending_angle, twisting_angle):
    position = compute_trunk_position(angle)
    twisted = abs(twisting_angle) >= 8
    bent = abs(90 - bending_angle) >= 15
    adjustment = 1 if (twisted or bent) else 0
    return min(position + adjustment, 5)


def compute_upper_arm_position(angle):
    if -20 <= angle <= 20:
        return 1
    elif angle < -20 or 20 < angle <= 45:
        return 2
    elif 45 < angle <= 90:
        return 3
    else:
        return 4


def compute_wrist_score(angle):
    # Deviation/twist adjustment not modeled: not derivable from ErgoData today.
    return 1 if abs(angle) <= 15 else 2


def compute_score(ergo_msg):
    from arise_ergo_msgs.msg import RebaScore

    rs_msg = RebaScore()

    neck_score = compute_neck_score(ergo_msg.neck_angle, ergo_msg.neck_bending_angle)
    trunk_score = compute_trunk_score(
        ergo_msg.trunk_angle, ergo_msg.trunk_bending_angle, ergo_msg.trunk_twisting_angle)

    # TO DO: derive from left/right knee angle once their sign convention is
    # validated against the REBA worksheet; assume bilateral, well-supported for now.
    legs_score = 1

    posture_score_a = int(TABLE_A[neck_score - 1][trunk_score - 1][legs_score - 1])
    force_load_score = int(ergo_msg.external_load)
    score_a = posture_score_a + force_load_score

    step4_left = compute_upper_arm_position(180 - ergo_msg.left_arm_angle)
    step4_right = compute_upper_arm_position(180 - ergo_msg.right_arm_angle)
    shoulder_left_raise = rl.compute_step1_shoulder_raised(ergo_msg.left_shoulder_angle)
    shoulder_right_raise = rl.compute_step1_shoulder_raised(ergo_msg.right_shoulder_angle)
    abducted_left = rl.compute_step1_arm_abducted(
        ergo_msg.left_arm_angle, ergo_msg.left_arm_abduction_angle)
    abducted_right = rl.compute_step1_arm_abducted(
        ergo_msg.right_arm_angle, ergo_msg.right_arm_abduction_angle)

    left_upper_arm_score = step4_left + shoulder_left_raise + abducted_left
    right_upper_arm_score = step4_right + shoulder_right_raise + abducted_right
    upper_arm_score = min(max(left_upper_arm_score, right_upper_arm_score, 1), 6)

    left_lower_arm_score = rl.compute_step2a(ergo_msg.left_elbow_angle)
    right_lower_arm_score = rl.compute_step2a(ergo_msg.right_elbow_angle)
    lower_arm_score = max(left_lower_arm_score, right_lower_arm_score)

    left_wrist_score = compute_wrist_score(ergo_msg.left_wrist_angle)
    right_wrist_score = compute_wrist_score(ergo_msg.right_wrist_angle)
    wrist_score = max(left_wrist_score, right_wrist_score)

    posture_score_b = int(TABLE_B[upper_arm_score - 1][lower_arm_score - 1][wrist_score - 1])
    coupling_score = 0  # TO DO: grip quality not derivable from vision; assume good.
    score_b = posture_score_b + coupling_score

    reba_score = int(TABLE_C[min(score_a, 12) - 1][min(score_b, 12) - 1])
    activity_score = 0  # TO DO: requires temporal/repetition tracking, not single-frame data.
    reba_score = min(reba_score + activity_score, 15)

    rs_msg.full = reba_score
    rs_msg.trunk = trunk_score
    rs_msg.neck = neck_score
    rs_msg.legs = legs_score
    rs_msg.score_a = int(score_a)
    rs_msg.left_upper_arm = left_upper_arm_score
    rs_msg.right_upper_arm = right_upper_arm_score
    rs_msg.upper_arm = upper_arm_score
    rs_msg.left_lower_arm = left_lower_arm_score
    rs_msg.right_lower_arm = right_lower_arm_score
    rs_msg.lower_arm = lower_arm_score
    rs_msg.left_wrist = left_wrist_score
    rs_msg.right_wrist = right_wrist_score
    rs_msg.wrist = wrist_score
    rs_msg.score_b = int(score_b)

    return rs_msg
