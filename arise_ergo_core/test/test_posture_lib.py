from pathlib import Path
import math

import numpy as np
import pytest

from arise_ergo_core.lib import posture_lib as pl

# Intrinsics of a 640x480 camera (CameraInfo k, row-major).
K = [600.0, 0.0, 320.0, 0.0, 600.0, 240.0, 0.0, 0.0, 1.0]
WIDTH, HEIGHT = 640, 480


def _rot(axis, angle):
    """Rotation of `angle` degrees about a unit axis (Rodrigues)."""
    axis = np.asarray(axis, dtype=float)
    a = math.radians(angle)
    k = np.array([[0, -axis[2], axis[1]], [axis[2], 0, -axis[0]], [-axis[1], axis[0], 0]])
    return np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k


def _arm(shoulder, trunk_up, trunk_forward, outward, elevation, azimuth, elbow):
    """Elbow and wrist of an arm raised by `elevation` deg from hanging along
    the trunk, towards `azimuth` (0 forward, 90 out to the side), with the
    forearm bent by `elbow` deg forward/up from the upper arm."""
    e, a, b = (math.radians(x) for x in (elevation, azimuth, elbow))
    upper = math.cos(e) * -trunk_up + math.sin(e) * (
        math.cos(a) * trunk_forward + math.sin(a) * outward)
    bend = trunk_forward - (trunk_forward @ upper) * upper
    if np.linalg.norm(bend) < 1e-6:
        bend = trunk_up - (trunk_up @ upper) * upper
    bend /= np.linalg.norm(bend)
    elbow_point = shoulder + 0.3 * upper
    return elbow_point, elbow_point + 0.25 * (math.cos(b) * upper + math.sin(b) * bend)


def _body(trunk_flexion=0.0, trunk_side=0.0, neck_flexion=0.0, neck_side=0.0,
          distance=2.5, left_arm=(0, 0, 0), right_arm=(0, 0, 0)):
    """3D points (camera optical frame) of a person facing the camera.

    Body axes: forward (towards the camera), left, up. The trunk is flexed
    about the left axis or side bent about the forward axis, the head likewise
    relative to the trunk. The head is 0.65 m above the optical axis, so the
    camera sees it from below. The arms are (elevation, azimuth, elbow), see
    _arm.
    """
    forward, left, up = np.array([0, 0, -1.0]), np.array([1.0, 0, 0]), np.array([0, -1.0, 0])
    trunk = _rot(forward, -trunk_side) @ _rot(left, trunk_flexion)
    head = trunk @ _rot(forward, -neck_side) @ _rot(left, neck_flexion)

    mid_hip = np.array([0.0, 0.1, distance])
    mid_shoulder = mid_hip + 0.5 * (trunk @ up)
    head_centre = mid_shoulder + 0.25 * (head @ up)
    arms = {}
    for s, sign, arm in [("l", 1, left_arm), ("r", -1, right_arm)]:
        shoulder = mid_shoulder + sign * 0.18 * (trunk @ left)
        arms[s + "_elbow"], arms[s + "_wrist"] = _arm(
            shoulder, trunk @ up, trunk @ forward, sign * (trunk @ left), *arm)
    return {
        **arms,
        "mid_hip": mid_hip,
        "l_hip": mid_hip + 0.1 * left,
        "r_hip": mid_hip - 0.1 * left,
        "mid_shoulder": mid_shoulder,
        "l_shoulder": mid_shoulder + 0.18 * (trunk @ left),
        "r_shoulder": mid_shoulder - 0.18 * (trunk @ left),
        "l_ear": head_centre + 0.075 * (head @ left),
        "r_ear": head_centre - 0.075 * (head @ left),
        "nose": head_centre + 0.15 * pl.NOSE_DEPTH_RATIO * (head @ forward),
    }


def _pixel(point):
    x, y, z = point
    return K[0] * x / z + K[2], K[4] * y / z + K[5]


KEYPOINTS = [(pl.LEFT_HIP, "l_hip"), (pl.RIGHT_HIP, "r_hip"),
             (pl.LEFT_SHOULDER, "l_shoulder"), (pl.RIGHT_SHOULDER, "r_shoulder"),
             (pl.LEFT_EAR, "l_ear"), (pl.RIGHT_EAR, "r_ear"), (pl.NOSE, "nose"),
             (pl.LEFT_ELBOW, "l_elbow"), (pl.LEFT_WRIST, "l_wrist"),
             (pl.RIGHT_ELBOW, "r_elbow"), (pl.RIGHT_WRIST, "r_wrist")]


def _scene(body):
    """Skeleton2D keypoints of `body` and a 16UC1 depth image (mm) seeing it."""
    depth = np.zeros((HEIGHT, WIDTH), dtype=np.uint16)

    def paint(px, z):
        u, v = (int(round(c)) for c in px)
        depth[max(v - 4, 0):v + 5, max(u - 4, 0):u + 5] = round(z * 1000)

    for side in ["hip", "shoulder"]:
        left, right = body["l_" + side], body["r_" + side]
        paint(_pixel(left), left[2])
        paint(_pixel(right), right[2])
        paint((np.array(_pixel(left)) + _pixel(right)) / 2, body["mid_" + side][2])
    for joint in ["l_elbow", "l_wrist", "r_elbow", "r_wrist"]:
        paint(_pixel(body[joint]), body[joint][2])
    skeleton = [(0.0, 0.0, 0.0)] * 18
    for index, name in KEYPOINTS:
        u, v = _pixel(body[name])
        skeleton[index] = (u / WIDTH, v / HEIGHT, 0.9)
    return skeleton, depth


def _measure(skeleton, depth):
    return pl.compute_posture(pl.skeleton_points(skeleton, depth, K, scale=0.001))


# The head pitch model ignores part of the perspective (the nose is closer to
# the camera than the ears): a few degrees, most of it constant and removed by
# the neutral posture calibration, well within the 15-20 degree RULA/REBA bands.
TOLERANCE = 4


def test_upright_body_has_a_neutral_posture():
    assert _measure(*_scene(_body())) == pytest.approx([0, 0, 0, 0], abs=TOLERANCE)


@pytest.mark.parametrize("kwargs,expected", [
    ({"trunk_flexion": 30}, [30, 0, 0, 0]),
    ({"trunk_flexion": 60}, [60, 0, 0, 0]),
    ({"trunk_flexion": -10}, [-10, 0, 0, 0]),
    ({"trunk_side": 15}, [0, 15, 0, 0]),
    ({"neck_flexion": 25}, [0, 0, 25, 0]),
    ({"neck_flexion": -15}, [0, 0, -15, 0]),
    ({"neck_side": -20}, [0, 0, 0, -20]),
    # the neck angles are relative to the trunk
    ({"trunk_flexion": 40, "neck_flexion": 20}, [40, 0, 20, 0]),
    ({"trunk_side": 15, "neck_side": 10}, [0, 15, 0, 10]),
])
def test_posture_angles(kwargs, expected):
    assert _measure(*_scene(_body(**kwargs))) == pytest.approx(expected, abs=TOLERANCE)


def test_neck_flexion_does_not_depend_on_the_distance():
    near = _measure(*_scene(_body(neck_flexion=20, distance=1.8)))
    far = _measure(*_scene(_body(neck_flexion=20, distance=3.5)))
    assert near[pl.NECK_FLEXION] == pytest.approx(far[pl.NECK_FLEXION], abs=1)


def test_neck_angles_are_nan_without_the_face():
    skeleton, depth = _scene(_body(trunk_flexion=20))
    skeleton[pl.RIGHT_EAR] = skeleton[pl.RIGHT_EAR][:2] + (0.2,)
    points = pl.skeleton_points(skeleton, depth, K, scale=0.001)
    assert "nose" not in points["pixels"]
    posture = pl.compute_posture(points)
    assert posture[:2] == pytest.approx([20, 0], abs=1)
    assert np.isnan(posture[2:]).all()


def test_skeleton_points_are_back_projected_with_the_depth():
    body = _body()
    points = pl.skeleton_points(*_scene(body), K, scale=0.001)
    for name in ["mid_hip", "mid_shoulder", "l_hip", "r_shoulder"]:
        assert points[name] == pytest.approx(body[name], abs=0.01)


def test_depth_at_the_side_keypoints_does_not_change_the_posture():
    body = _body(trunk_flexion=20, neck_flexion=10)
    skeleton, depth = _scene(body)
    clean = _measure(skeleton, depth)
    for name, z in [("l_hip", 6000), ("r_shoulder", 2200)]:  # a wall, an arm
        u, v = (int(round(c)) for c in _pixel(body[name]))
        depth[v - 4:v + 5, u - 4:u + 5] = z
    points = pl.skeleton_points(skeleton, depth, K, scale=0.001)
    assert points["l_hip"][2] == pytest.approx(points["mid_hip"][2])
    assert pl.compute_posture(points) == pytest.approx(clean)


def test_implausible_trunk_length_is_not_measured():
    skeleton, depth = _scene(_body())
    # the pelvis depth hits a hand 1 m in front of the body
    u, v = (int(round(c)) for c in (np.array(_pixel(_body()["l_hip"]))
                                    + _pixel(_body()["r_hip"])) / 2)
    depth[v - 4:v + 5, u - 4:u + 5] = 1500
    assert np.isnan(_measure(skeleton, depth)).all()


def test_skeleton_points_need_visible_hips_and_shoulders():
    skeleton, depth = _scene(_body())
    skeleton[pl.RIGHT_HIP] = (skeleton[pl.RIGHT_HIP][0], 1.2, 0.9)  # below the image
    assert pl.skeleton_points(skeleton, depth, K, scale=0.001) is None

    skeleton, depth = _scene(_body())
    skeleton[pl.LEFT_SHOULDER] = skeleton[pl.LEFT_SHOULDER][:2] + (0.1,)
    assert pl.skeleton_points(skeleton, depth, K, scale=0.001) is None


def test_depth_at_ignores_invalid_pixels_and_the_outside_of_the_image():
    depth = np.zeros((10, 10), dtype=np.float32)
    depth[4:7, 4:7] = [[1.0, 1.1, 1.2], [1.0, np.nan, 1.2], [1.0, 1.1, 0.0]]
    assert pl.depth_at(depth, 5, 5) == pytest.approx(1.1)
    assert pl.depth_at(depth, 0, 0, half_window=1) is None
    assert pl.depth_at(depth, 12, 5) is None


def test_smoother_reduces_jitter_and_follows_a_held_posture():
    smoother = pl.PostureSmoother()
    rng = np.random.default_rng(0)
    raw, smoothed = [], []
    for i in range(90):  # 3 s at 30 fps around a neutral posture
        sample = rng.normal(0.0, 5.0, 4)
        raw.append(sample)
        smoothed.append(smoother(i / 30, sample))
    assert np.std(smoothed[30:]) < np.std(raw[30:]) / 2

    for i in range(90, 150):  # then 2 s bent forward
        last = smoother(i / 30, np.array([45.0, 0.0, 0.0, 0.0]))
    assert last[0] == pytest.approx(45, abs=2)


def test_smoother_keeps_the_last_value_of_an_unmeasured_angle_for_a_while():
    smoother = pl.PostureSmoother()
    smoother(0.0, np.array([10.0, 0.0, 5.0, 0.0]))
    smoothed = smoother(0.1, np.array([10.0, 0.0, np.nan, np.nan]))
    assert smoothed[2:] == pytest.approx([5.0, 0.0])
    smoothed = smoother(pl.MEASURE_HOLD + 0.5, np.array([10.0, 0.0, np.nan, np.nan]))
    assert np.isnan(smoothed[2:]).all()
    assert np.isnan(pl.PostureSmoother()(0.0, np.full(4, np.nan))).all()


def _still(neutral, start, duration, value, rate=30):
    """Feeds `neutral` a constant posture for `duration` s; True if it calibrated."""
    done = False
    for i in range(int(duration * rate)):
        done |= neutral.add(start + i / rate, np.array(value, dtype=float))
    return done


def test_neutral_posture_is_the_mean_of_the_first_still_seconds():
    neutral = pl.NeutralPosture()
    rng = np.random.default_rng(0)
    calibrated = False
    for i in range(60):  # 2 s of a still person, with measure noise
        calibrated |= neutral.add(i / 30, np.array([8.0, -3.0, 12.0, 2.0])
                                  + rng.normal(0, 1.0, 4))
    assert calibrated
    assert neutral.value == pytest.approx([8, -3, 12, 2], abs=1)
    # later postures do not change it
    assert not _still(neutral, 2.0, 2.0, [40, 0, 0, 0])
    assert neutral.value == pytest.approx([8, -3, 12, 2], abs=1)


def test_neutral_posture_waits_for_the_person_to_keep_still():
    neutral = pl.NeutralPosture()
    for i in range(90):  # 3 s bending up and down
        neutral.add(i / 30, np.array([30 * math.sin(i / 10), 0, 0, 0]))
    assert neutral.value is None
    assert _still(neutral, 3.0, 2.0, [5, 0, 0, 0])
    # the window may still hold the last, slow, part of the movement
    assert neutral.value == pytest.approx([5, 0, 0, 0], abs=2)


def test_neutral_posture_needs_every_angle_measured():
    neutral = pl.NeutralPosture()
    assert not _still(neutral, 0.0, 3.0, [5, 0, np.nan, np.nan])
    # a missing face restarts the still period
    _still(neutral, 3.0, 1.5, [5, 0, 0, 0])
    neutral.add(4.5, np.array([5, 0, np.nan, 0]))
    assert not _still(neutral, 4.6, 1.5, [5, 0, 0, 0])
    assert _still(neutral, 6.1, 1.0, [5, 0, 0, 0])


def test_neutral_posture_reset_calibrates_again():
    neutral = pl.NeutralPosture()
    _still(neutral, 0.0, 2.0, [5, 0, 0, 0])
    neutral.reset()
    assert neutral.value is None
    assert _still(neutral, 10.0, 2.0, [7, 1, 3, 0])
    assert neutral.value == pytest.approx([7, 1, 3, 0])


def test_reference_is_saved_and_loaded(tmp_path):
    path = tmp_path / "reference.json"
    assert pl.load_reference(path) is None
    pl.save_reference(path, np.array([1.5, -0.5, 32.2, 0.8]), body="abcde")
    assert pl.load_reference(path) == pytest.approx([1.5, -0.5, 32.2, 0.8])


@pytest.mark.parametrize("content", [
    "not json", '{"neutral_posture": [1, 2]}', '[1, 2, 3, 4]',
    '{"neutral_posture": [1, 2, null, 4]}'])
def test_invalid_reference_file_is_reported(tmp_path, content):
    path = tmp_path / "reference.json"
    path.write_text(content)
    with pytest.raises(ValueError):
        pl.load_reference(path)


def _arms(**kwargs):
    """Measured arm angles of a synthetic body, by ErgoData field."""
    points = pl.skeleton_points(*_scene(_body(**kwargs)), K, scale=0.001)
    return dict(zip(pl.ARM_FIELDS, pl.compute_arm_angles(points)))


ARM_TOLERANCE = 3


def test_hanging_straight_arms():
    arms = _arms()
    for side in ["left", "right"]:
        assert arms[side + "_arm_angle"] == pytest.approx(180, abs=ARM_TOLERANCE)
        assert arms[side + "_elbow_angle"] == pytest.approx(0, abs=ARM_TOLERANCE)


def test_arms_stretched_forward():
    arms = _arms(left_arm=(90, 0, 0), right_arm=(90, 0, 0))
    for side in ["left", "right"]:
        assert arms[side + "_arm_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)
        assert arms[side + "_arm_abduction_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)
        assert arms[side + "_elbow_angle"] == pytest.approx(0, abs=ARM_TOLERANCE)
        assert arms[side + "_arm_outline_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)


def test_arms_out_to_the_side_and_overhead():
    arms = _arms(left_arm=(90, 90, 0), right_arm=(160, 0, 0))
    assert arms["left_arm_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)
    assert arms["left_arm_abduction_angle"] == pytest.approx(180, abs=ARM_TOLERANCE)
    assert arms["left_arm_outline_angle"] == pytest.approx(0, abs=ARM_TOLERANCE)
    assert arms["right_arm_angle"] == pytest.approx(20, abs=ARM_TOLERANCE)


def test_bent_elbow_and_arm_across_the_body():
    arms = _arms(left_arm=(0, 0, 90), right_arm=(60, -45, 0))
    assert arms["left_arm_angle"] == pytest.approx(180, abs=ARM_TOLERANCE)
    assert arms["left_elbow_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)
    # the right wrist reaches past the sternum: across the midline
    assert arms["right_arm_midline_angle"] > 90


def test_arm_angles_are_relative_to_the_trunk():
    # bent forward 40 deg, arms along the trunk: not raised
    assert _arms(trunk_flexion=40)["left_arm_angle"] == \
        pytest.approx(180, abs=ARM_TOLERANCE)
    # bent forward 40 deg, arms hanging straight down: raised 40 deg from the trunk
    assert _arms(trunk_flexion=40, left_arm=(40, 0, 0))["left_arm_angle"] == \
        pytest.approx(140, abs=ARM_TOLERANCE)


def test_arm_on_the_background_gets_the_sternum_depth():
    body = _body()
    skeleton, depth = _scene(body)
    for joint in ["l_elbow", "l_wrist"]:
        u, v = (int(round(c)) for c in _pixel(body[joint]))
        depth[v - 4:v + 5, u - 4:u + 5] = 6000  # a wall behind
    points = pl.skeleton_points(skeleton, depth, K, scale=0.001)
    assert points["l_elbow"][2] == pytest.approx(points["mid_shoulder"][2])
    arms = dict(zip(pl.ARM_FIELDS, pl.compute_arm_angles(points)))
    assert arms["left_arm_angle"] == pytest.approx(180, abs=ARM_TOLERANCE)


def test_arm_without_a_visible_wrist():
    skeleton, depth = _scene(_body(left_arm=(90, 0, 0)))
    skeleton[pl.LEFT_WRIST] = skeleton[pl.LEFT_WRIST][:2] + (0.1,)
    points = pl.skeleton_points(skeleton, depth, K, scale=0.001)
    arms = dict(zip(pl.ARM_FIELDS, pl.compute_arm_angles(points)))
    assert arms["left_arm_angle"] == pytest.approx(90, abs=ARM_TOLERANCE)
    assert math.isnan(arms["left_elbow_angle"])
    assert math.isnan(arms["left_arm_outline_angle"])


def test_impossible_trunk_is_not_measured():
    assert np.isnan(_measure(*_scene(_body(trunk_flexion=130)))).all()


def test_relative_posture_drops_an_impossible_neck():
    reference = np.array([2.0, 0.0, 30.0, 1.0])
    assert pl.relative_posture(np.array([42.0, 5.0, 40.0, 1.0]), reference) == \
        pytest.approx([40, 5, 10, 0])
    posture = pl.relative_posture(np.array([42.0, 5.0, -70.0, 1.0]), reference)
    assert posture[:2] == pytest.approx([40, 5])
    assert np.isnan(posture[2:]).all()


# --- validity flags ---------------------------------------------------------

POSTURE = np.array([20.0, 2.0, 10.0, 1.0])
ARMS = np.arange(len(pl.ARM_FIELDS), dtype=float)


def test_validity_all_measured_and_fresh():
    assert pl.validity(POSTURE, ARMS, fresh=True) == dict.fromkeys(pl.VALIDITY_FIELDS, True)


def test_validity_nothing_is_valid_once_the_measure_is_stale():
    # The calculator then falls back to the upright body model: not a measure.
    assert pl.validity(POSTURE, ARMS, fresh=False) == dict.fromkeys(pl.VALIDITY_FIELDS, False)


def test_validity_no_posture_yet_leaves_only_the_arms():
    # No neutral reference yet (or no depth): trunk and neck are not measured.
    flags = pl.validity(None, ARMS, fresh=True)
    assert flags == {"trunk_valid": False, "neck_valid": False,
                     "left_arm_valid": True, "right_arm_valid": True}


def test_validity_one_nan_angle_invalidates_its_group_only():
    posture = POSTURE.copy()
    posture[pl.NECK_SIDE_BENDING] = np.nan
    arms = ARMS.copy()
    arms[pl.ARM_FIELDS.index("right_elbow_angle")] = np.nan
    flags = pl.validity(posture, arms, fresh=True)
    assert flags == {"trunk_valid": True, "neck_valid": False,
                     "left_arm_valid": True, "right_arm_valid": False}


def test_validity_fields_are_ergodata_fields():
    msg = (Path(pl.__file__).resolve().parents[3] / "arise_ergo_msgs" / "msg" / "ErgoData.msg").read_text()
    for field in pl.VALIDITY_FIELDS + ("in_view",):
        assert f"bool {field}" in msg
