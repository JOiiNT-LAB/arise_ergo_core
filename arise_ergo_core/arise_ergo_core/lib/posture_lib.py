"""Trunk and neck posture from the 2D skeleton and the aligned depth image.

hri_body_detect publishes the waist and head joints of its body URDF always at
0, so the trunk and neck read from tf are those of an upright body. Here they
are measured instead, for a person roughly facing the camera:

- the trunk from depth: the pelvis and the sternum (the 2D midpoints of the
  hips and of the shoulders) are back-projected with the depth image aligned
  to the color camera, and the trunk angles are those of the segment between
  them, about 0.5 m long;
- the neck from the 2D face keypoints, which are far more precise than the
  depth over the few centimetres of a neck: the head pitch from how far the
  nose is below the line of the ears, the head roll from the slope of that
  line; the neck angles are the head angles relative to the trunk;
- the arms from the shoulders, elbows and wrists back-projected with the
  depth, relative to the measured trunk (compute_arm_angles).

3D points are in the camera optical frame (x right, y down, z forward). The
vertical is the camera's -y axis: a tilted camera adds a constant offset, as
do the shape of the face and the depth being that of the body surface. The
neutral posture reference, measured once on a person standing upright and
subtracted from every posture, removes them.

A posture is [trunk_flexion, trunk_side_bending, neck_flexion,
neck_side_bending] in degrees: flexion is positive forward, side bending
positive to the person's left, the neck angles are relative to the trunk. An
angle that cannot be measured is NaN.
"""

import json
import math
from collections import deque

import numpy as np

# hri_msgs/Skeleton2D indices
NOSE = 0
NECK = 1
RIGHT_SHOULDER = 2
RIGHT_ELBOW = 3
RIGHT_WRIST = 4
LEFT_SHOULDER = 5
LEFT_ELBOW = 6
LEFT_WRIST = 7
RIGHT_HIP = 8
LEFT_HIP = 11
LEFT_EAR = 16
RIGHT_EAR = 17

# Keypoints with a lower visibility (Skeleton2D c) are not used.
MIN_VISIBILITY = 0.5
# Half size (px) of the window whose median depth is taken at a keypoint.
DEPTH_HALF_WINDOW = 3
# Range (m) of the measured pelvis-to-sternum length of a real trunk; outside
# it the depth hit something else (a hand, a table) and the trunk is not
# measured.
SPINE_LENGTH_RANGE = (0.25, 0.8)
# Distance of the nose tip in front of the line of the ears, over the distance
# between the ears: converts the drop of the nose below that line (2D) into
# the sine of the head pitch.
NOSE_DEPTH_RATIO = 0.7
# Measured angles (deg) outside these ranges are impossible for a body (the
# depth or the keypoints are wrong, e.g. the face looking at the floor in a
# deep bend): they are not measured. The neck one is before the calibration,
# which removes about 30 deg.
TRUNK_FLEXION_RANGE = (-45, 120)
NECK_FLEXION_RANGE = (-100, 130)
# Anatomical range (deg) of the neck flexion relative to the trunk, applied
# once the neutral posture reference is removed (see relative_posture).
NECK_RELATIVE_RANGE = (-70, 90)
# Elbows and wrists are thin: their depth is the nearest surface around them
# (this quantile of the window), not the background behind. A depth outside
# this range (m) from the sternum one is not the arm, which then gets the
# sternum depth.
LIMB_DEPTH_QUANTILE = 0.2
LIMB_DEPTH_RANGE = (-1.0, 0.3)
# Upper arm and forearm lengths over the measured trunk (pelvis to sternum)
# length, from anthropometric tables. The depth step from shoulder to elbow and
# from elbow to wrist cannot exceed what these lengths (times the margin)
# allow, given how far apart the joints are in the image.
UPPER_ARM_RATIO = 0.6
FOREARM_RATIO = 0.5
LIMB_LENGTH_MARGIN = 1.3
# A wrist closer than this (m, in the image plane) to its elbow is a forearm
# pointing at the camera: the hand covers the elbow, whose depth is then the
# one that best fits the arm lengths between the shoulder and the wrist.
ELBOW_OCCLUSION_DISTANCE = 0.12
# Value of the abduction, outline and midline angles when the projected arm
# vanishes (arm along the trunk), as in ergodata_calculator.
NEUTRAL_ARM_PLANE_ANGLE = 90.0

UP = np.array([0.0, -1.0, 0.0])

TRUNK_FLEXION = 0
TRUNK_SIDE_BENDING = 1
NECK_FLEXION = 2
NECK_SIDE_BENDING = 3
POSTURE_SIZE = 4

# ErgoData fields computed by compute_arm_angles, in its output order.
ARM_FIELDS = (
    "left_arm_angle", "right_arm_angle",
    "left_arm_abduction_angle", "right_arm_abduction_angle",
    "left_elbow_angle", "right_elbow_angle",
    "left_arm_outline_angle", "right_arm_outline_angle",
    "left_arm_midline_angle", "right_arm_midline_angle",
)

# One Euro filter of the posture angles: below MIN_CUTOFF (Hz) the keypoint
# jitter is smoothed out; BETA raises the cutoff with the angular speed
# (deg/s), so real movements are followed without lag.
SMOOTHING_MIN_CUTOFF = 0.5
SMOOTHING_BETA = 0.01
SMOOTHING_D_CUTOFF = 1.0
# An angle that is not measured any more keeps its last value this long (s).
MEASURE_HOLD = 2.0

# Automatic neutral posture calibration (see NeutralPosture): how long (s) a
# person must keep still, how much (deg, standard deviation of the measured
# angles) they may move meanwhile, and the fewest measures it takes.
CALIBRATION_DURATION = 2.0
CALIBRATION_MAX_STD = 5.0
CALIBRATION_MIN_SAMPLES = 10


def depth_at(depth, u, v, scale=1.0, half_window=DEPTH_HALF_WINDOW, quantile=0.5):
    """Valid depth (m) around pixel (u, v) of a depth image, or None.

    The median of the window, or another `quantile`. `scale` converts the
    image values to metres (0.001 for 16UC1 millimetres).
    """
    height, width = depth.shape
    u, v = int(round(u)), int(round(v))
    if not (0 <= u < width and 0 <= v < height):
        return None
    patch = depth[max(v - half_window, 0):v + half_window + 1,
                  max(u - half_window, 0):u + half_window + 1]
    valid = patch[np.isfinite(patch) & (patch > 0)]
    if valid.size == 0:
        return None
    return float(np.quantile(valid, quantile)) * scale


def backproject(u, v, z, k):
    """Point in the optical frame seen at pixel (u, v) at depth z.

    `k` is the row-major 3x3 intrinsic matrix (sensor_msgs/CameraInfo k).
    """
    fx, cx, fy, cy = k[0], k[2], k[4], k[5]
    return np.array([(u - cx) * z / fx, (v - cy) * z / fy, z])


def skeleton_points(skeleton, depth, k, scale=1.0):
    """Points of the trunk and face of a 2D skeleton, or None.

    `skeleton` lists the (x, y, c) of each Skeleton2D keypoint, x and y
    normalised to the size of `depth`, the depth image aligned to the image
    the skeleton was detected in. Returns a dict with the 3D mid_hip,
    mid_shoulder, l_hip, r_hip, l_shoulder and r_shoulder, the 3D l_elbow,
    l_wrist, r_elbow and r_wrist that are visible, and "pixels": the image
    positions of l_shoulder, r_shoulder and, if all are visible, l_ear, r_ear
    and nose (and then "head_elevation"). None if the hips or the shoulders
    are not visible or have no depth.

    The depth is sampled at the 2D midpoints (the pelvis and the sternum). The
    hips and the shoulders lie on the silhouette edges, where the depth hits
    the background, an arm or a table: they get the depth of the middle point
    instead, so the left-right axes of the body are parallel to the image.
    """
    height, width = depth.shape

    def pixel(*indices):
        points = [skeleton[i] for i in indices]
        if any(c < MIN_VISIBILITY or not (0 <= x <= 1 and 0 <= y <= 1)
               for x, y, c in points):
            return None
        return (np.mean([x for x, _, _ in points]) * width,
                np.mean([y for _, y, _ in points]) * height)

    def point(px, z=None):
        if z is None:
            z = depth_at(depth, *px, scale=scale)
        return None if z is None else backproject(*px, z, k)

    hips_px = pixel(LEFT_HIP, RIGHT_HIP)
    shoulders_px = pixel(LEFT_SHOULDER, RIGHT_SHOULDER)
    if hips_px is None or shoulders_px is None:
        return None
    mid_hip = point(hips_px)
    mid_shoulder = point(shoulders_px)
    if mid_hip is None or mid_shoulder is None:
        return None

    points = {
        "mid_hip": mid_hip,
        "mid_shoulder": mid_shoulder,
        "l_hip": point(pixel(LEFT_HIP), mid_hip[2]),
        "r_hip": point(pixel(RIGHT_HIP), mid_hip[2]),
        "l_shoulder": point(pixel(LEFT_SHOULDER), mid_shoulder[2]),
        "r_shoulder": point(pixel(RIGHT_SHOULDER), mid_shoulder[2]),
        "pixels": {
            "l_shoulder": np.array(pixel(LEFT_SHOULDER)),
            "r_shoulder": np.array(pixel(RIGHT_SHOULDER)),
        },
    }
    spine_length = np.linalg.norm(mid_shoulder - mid_hip)

    def limb_point(parent, px, max_length):
        """Joint seen at `px`, at most `max_length` from `parent`."""
        flat = backproject(*px, parent[2], k)  # at the depth of the parent
        step = 0.0
        z = depth_at(depth, *px, scale=scale, quantile=LIMB_DEPTH_QUANTILE)
        if z is not None and \
                LIMB_DEPTH_RANGE[0] <= z - mid_shoulder[2] <= LIMB_DEPTH_RANGE[1]:
            step = z - parent[2]
        reach = math.sqrt(max(max_length ** 2 - np.sum((flat - parent)[:2] ** 2), 0))
        return backproject(*px, parent[2] + np.clip(step, -reach, reach), k)

    def covered_elbow(shoulder, px, wrist, upper, forearm):
        """Elbow hidden by its hand: the depth that best fits the arm lengths."""
        candidates = np.array([backproject(*px, z, k) for z in
                               shoulder[2] + np.linspace(-upper, upper, 101)])
        cost = (np.linalg.norm(candidates - shoulder, axis=1) - upper) ** 2 + \
            (np.linalg.norm(wrist - candidates, axis=1) - forearm) ** 2
        return candidates[np.argmin(cost)]

    upper = UPPER_ARM_RATIO * spine_length
    forearm = FOREARM_RATIO * spine_length
    margin = LIMB_LENGTH_MARGIN
    for s, elbow_index, wrist_index in [("l", LEFT_ELBOW, LEFT_WRIST),
                                        ("r", RIGHT_ELBOW, RIGHT_WRIST)]:
        shoulder = points[s + "_shoulder"]
        elbow_px, wrist_px = pixel(elbow_index), pixel(wrist_index)
        if wrist_px is None or elbow_px is None:
            if elbow_px is not None:
                points[s + "_elbow"] = limb_point(shoulder, elbow_px, upper * margin)
            if wrist_px is not None:
                points[s + "_wrist"] = limb_point(
                    shoulder, wrist_px, (upper + forearm) * margin)
            continue
        covered = np.linalg.norm(
            (backproject(*wrist_px, shoulder[2], k)
             - backproject(*elbow_px, shoulder[2], k))[:2]) < ELBOW_OCCLUSION_DISTANCE
        if covered:
            wrist = limb_point(shoulder, wrist_px, (upper + forearm) * margin)
            elbow = covered_elbow(shoulder, elbow_px, wrist, upper, forearm)
        else:
            elbow = limb_point(shoulder, elbow_px, upper * margin)
            wrist = limb_point(elbow, wrist_px, forearm * margin)
        points[s + "_elbow"], points[s + "_wrist"] = elbow, wrist

    face = [pixel(i) for i in (LEFT_EAR, RIGHT_EAR, NOSE)]
    if all(px is not None for px in face):
        points["pixels"].update(
            zip(["l_ear", "r_ear", "nose"], (np.array(px) for px in face)))
        # Elevation of the line of sight to the head: a head seen from below
        # looks pitched back by this angle.
        ears_v = (face[0][1] + face[1][1]) / 2
        points["head_elevation"] = math.degrees(math.atan2(k[5] - ears_v, k[4]))
    return points


def _unit(v):
    norm = np.linalg.norm(v)
    return v / norm if norm > 1e-9 else None


def _slope(left, right):
    """Image angle (deg, y down) of the line from `right` to `left`."""
    return math.degrees(math.atan2(left[1] - right[1], left[0] - right[0]))


def head_pitch(l_ear, r_ear, nose):
    """Head pitch (deg, positive looking down) from 2D face keypoints.

    The nose tip is NOSE_DEPTH_RATIO ear distances in front of the line of
    the ears: pitching the head moves it across that line, perpendicularly to
    it in the image, by that distance times the sine of the pitch.
    """
    across = l_ear - r_ear
    width = np.linalg.norm(across)
    if width < 1e-9:
        return math.nan
    down = np.array([-across[1], across[0]]) / width
    drop = (nose - (l_ear + r_ear) / 2) @ down
    return math.degrees(math.asin(np.clip(drop / (NOSE_DEPTH_RATIO * width), -1, 1)))


def compute_posture(points):
    """Posture (see the module docstring) of the points of skeleton_points."""
    posture = np.full(POSTURE_SIZE, np.nan)

    # Heading of the body from the hip line, in the horizontal plane.
    left = _unit((points["l_hip"] - points["r_hip"]) * [1.0, 0.0, 1.0])
    spine = points["mid_shoulder"] - points["mid_hip"]
    length = np.linalg.norm(spine)
    if left is None or not SPINE_LENGTH_RANGE[0] <= length <= SPINE_LENGTH_RANGE[1]:
        return posture
    forward = np.cross(left, UP)
    flexion = math.degrees(math.atan2(spine @ forward, spine @ UP))
    if not TRUNK_FLEXION_RANGE[0] <= flexion <= TRUNK_FLEXION_RANGE[1]:
        return posture
    posture[TRUNK_FLEXION] = flexion
    posture[TRUNK_SIDE_BENDING] = math.degrees(math.asin(spine @ left / length))

    pixels = points["pixels"]
    if "nose" not in pixels:
        return posture
    pitch = head_pitch(pixels["l_ear"], pixels["r_ear"], pixels["nose"]) \
        + points.get("head_elevation", 0.0)
    if not NECK_FLEXION_RANGE[0] <= pitch - flexion <= NECK_FLEXION_RANGE[1]:
        return posture
    posture[NECK_FLEXION] = pitch - flexion
    # In the image (y down) a line tilting towards the person's left side has
    # a positive slope; the neck one is the slope of the ears over the
    # shoulders.
    roll = _slope(pixels["l_ear"], pixels["r_ear"]) - \
        _slope(pixels["l_shoulder"], pixels["r_shoulder"])
    posture[NECK_SIDE_BENDING] = (roll + 180) % 360 - 180
    return posture


def _angle(u, v, default=None):
    """Angle (deg) between u and v; `default` (or NaN) if either is ~zero."""
    nu, nv = np.linalg.norm(u), np.linalg.norm(v)
    if nu < 1e-6 or nv < 1e-6:
        return math.nan if default is None else default
    return math.degrees(math.acos(np.clip(u @ v / (nu * nv), -1, 1)))


def compute_arm_angles(points):
    """The ARM_FIELDS angles of the points of skeleton_points (NaN if unknown).

    Same conventions as ergodata_calculator, but relative to the measured
    trunk: the arm angle is 180 with the arm hanging along the trunk and 90
    with it horizontal; the abduction angle is the direction of the upper arm
    across the trunk from the line towards the other shoulder (90 forward,
    180 out to the side); the elbow angle is 0 with the arm straight; the
    outline and midline angles are the directions of the wrist, from the
    shoulder and from the sternum, against the line out of the shoulder (0
    out to the side, 90 forward, above 90 across the body).
    """
    angles = dict.fromkeys(ARM_FIELDS, math.nan)
    trunk_up = _unit(points["mid_shoulder"] - points["mid_hip"])
    if trunk_up is None:
        return np.array([angles[f] for f in ARM_FIELDS])

    def across(v):
        """v projected on the plane across the trunk."""
        return v - (v @ trunk_up) * trunk_up

    for side, other in [("left", "r"), ("right", "l")]:
        s = side[0]
        shoulder, elbow, wrist = (points.get(f"{s}_{j}") for j in
                                  ("shoulder", "elbow", "wrist"))
        outward = shoulder - points[f"{other}_shoulder"]
        if elbow is not None:
            upper = elbow - shoulder
            angles[f"{side}_arm_angle"] = _angle(upper, trunk_up)
            angles[f"{side}_arm_abduction_angle"] = _angle(
                across(upper), -outward, default=NEUTRAL_ARM_PLANE_ANGLE)
            if wrist is not None:
                angles[f"{side}_elbow_angle"] = _angle(upper, wrist - elbow)
        if wrist is not None:
            angles[f"{side}_arm_outline_angle"] = _angle(
                across(wrist - shoulder), across(outward),
                default=NEUTRAL_ARM_PLANE_ANGLE)
            angles[f"{side}_arm_midline_angle"] = _angle(
                across(wrist - points["mid_shoulder"]), across(outward),
                default=NEUTRAL_ARM_PLANE_ANGLE)
    return np.array([angles[f] for f in ARM_FIELDS])


def relative_posture(measured, reference):
    """Measured posture minus the neutral posture reference.

    A neck flexion outside NECK_RELATIVE_RANGE is a wrong measure (the face
    turned away in a deep bend): the neck angles become NaN.
    """
    posture = measured - reference
    if not NECK_RELATIVE_RANGE[0] <= posture[NECK_FLEXION] <= NECK_RELATIVE_RANGE[1]:
        posture[NECK_FLEXION:] = np.nan
    return posture


class OneEuroFilter:
    """One Euro filter (Casiez et al., CHI 2012) of a scalar signal."""

    def __init__(self, min_cutoff, beta, d_cutoff):
        self.min_cutoff = min_cutoff
        self.beta = beta
        self.d_cutoff = d_cutoff
        self.t = None
        self.x = None
        self.dx = 0.0

    @staticmethod
    def _alpha(dt, cutoff):
        r = 2 * math.pi * cutoff * dt
        return r / (r + 1)

    def __call__(self, t, x):
        if self.t is None:
            self.t, self.x = t, x
            return x
        dt = t - self.t
        if dt <= 0:
            return self.x
        dx = (x - self.x) / dt
        self.dx += self._alpha(dt, self.d_cutoff) * (dx - self.dx)
        cutoff = self.min_cutoff + self.beta * abs(self.dx)
        self.x += self._alpha(dt, cutoff) * (x - self.x)
        self.t = t
        return self.x


class PostureSmoother:
    """One Euro filter on each of `size` angles.

    A NaN (an angle not measured) keeps the last value for `hold` seconds,
    then gives NaN.
    """

    def __init__(self, size=POSTURE_SIZE, hold=MEASURE_HOLD):
        self.hold = hold
        self.filters = [
            OneEuroFilter(SMOOTHING_MIN_CUTOFF, SMOOTHING_BETA, SMOOTHING_D_CUTOFF)
            for _ in range(size)]

    def __call__(self, t, angles):
        """Smoothed angles for the measure taken at time `t` (s)."""
        smoothed = np.full(len(self.filters), np.nan)
        for i, (f, angle) in enumerate(zip(self.filters, angles)):
            if not math.isnan(angle):
                smoothed[i] = f(t, angle)
            elif f.t is not None and t - f.t <= self.hold:
                smoothed[i] = f.x
        return smoothed


def load_reference(path):
    """Neutral posture saved by save_reference, or None if there is no file.

    Raises ValueError if the file exists but does not hold a posture.
    """
    try:
        with open(path) as f:
            data = json.load(f)
    except FileNotFoundError:
        return None
    except (OSError, json.JSONDecodeError) as e:
        raise ValueError(f"cannot read {path}: {e}") from e
    posture = np.array(data.get("neutral_posture", []), dtype=float) \
        if isinstance(data, dict) else np.array([])
    if posture.shape != (POSTURE_SIZE,) or np.isnan(posture).any():
        raise ValueError(f"{path} has no valid neutral_posture of {POSTURE_SIZE} angles")
    return posture


def save_reference(path, posture, **info):
    """Saves the neutral posture to `path` (JSON), with extra `info` fields."""
    data = {
        "neutral_posture": [round(float(angle), 2) for angle in posture],
        "angles": ["trunk_flexion", "trunk_side_bending", "neck_flexion",
                   "neck_side_bending"],
        **info,
    }
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
        f.write("\n")


class NeutralPosture:
    """Automatic neutral posture calibration from one person.

    The neutral posture is the mean measured posture over the first
    `duration` seconds in which the person keeps still (no angle with a
    standard deviation above `max_std` degrees) with every angle measured,
    standing upright and looking ahead. It removes the offsets of the measure
    (camera tilt, face shape, body surface).
    """

    def __init__(self, duration=CALIBRATION_DURATION, max_std=CALIBRATION_MAX_STD,
                 min_samples=CALIBRATION_MIN_SAMPLES):
        self.duration = duration
        self.max_std = max_std
        self.min_samples = min_samples
        self.samples = deque()
        self.value = None

    def add(self, t, posture):
        """Feed one measured posture; returns True when it completes the calibration."""
        if self.value is not None:
            return False
        if np.isnan(posture).any():
            self.samples.clear()
            return False
        self.samples.append((t, posture))
        while t - self.samples[0][0] > self.duration:
            self.samples.popleft()
        if t - self.samples[0][0] < 0.9 * self.duration or \
                len(self.samples) < self.min_samples:
            return False
        postures = np.array([p for _, p in self.samples])
        if (postures.std(axis=0) > self.max_std).any():
            return False
        self.value = postures.mean(axis=0)
        return True

    def reset(self):
        """Calibrate again, on the next still moment."""
        self.samples.clear()
        self.value = None


# Validity flags of ErgoData, one per group of angles measured from the skeleton
# and the depth. Without a fresh measure the calculator falls back to the body
# model of hri_body_detect (tf), always upright: such a sample would look valid and
# low-risk, so these flags say it is not.
VALIDITY_FIELDS = ("trunk_valid", "neck_valid", "left_arm_valid", "right_arm_valid")


def validity(posture, arms, fresh):
    """{VALIDITY_FIELDS: bool} of one sample.

    posture: smoothed relative posture (POSTURE_SIZE angles) or None (not
    measured, or no neutral reference yet); arms: smoothed ARM_FIELDS angles or
    None; fresh: the last measure is younger than MEASURE_HOLD. A group is valid
    only if every angle of it is known.
    """
    flags = dict.fromkeys(VALIDITY_FIELDS, False)
    if not fresh:
        return flags
    if posture is not None:
        flags["trunk_valid"] = not np.isnan(posture[[TRUNK_FLEXION, TRUNK_SIDE_BENDING]]).any()
        flags["neck_valid"] = not np.isnan(posture[[NECK_FLEXION, NECK_SIDE_BENDING]]).any()
    if arms is not None:
        for side in ("left", "right"):
            angles = [a for f, a in zip(ARM_FIELDS, arms) if f.startswith(side)]
            flags[f"{side}_arm_valid"] = not np.isnan(angles).any()
    return flags
