from types import SimpleNamespace

import pytest

from arise_ergo_core.lib import rula_lib as rl


@pytest.mark.parametrize("angle,expected", [(100, 4), (60, 3), (30, 2), (-30, 2), (10, 1)])
def test_compute_step1a(angle, expected):
    assert rl.compute_step1a(angle) == expected


@pytest.mark.parametrize("angle,expected", [(97, 1), (120, 1), (96, 0), (0, 0)])
def test_compute_step1_shoulder_raised(angle, expected):
    assert rl.compute_step1_shoulder_raised(angle) == expected


@pytest.mark.parametrize(
    "arm_angle,abduction_angle,expected",
    [
        (90, 175, 1),   # raised 90 deg, straight out to the side
        (150, 140, 1),  # raised 30 deg, more to the side than forward
        (170, 175, 0),  # nearly hanging
        (90, 95, 0),    # raised forward
        (90, 10, 0),    # across the body
    ],
)
def test_compute_step1_arm_abducted(arm_angle, abduction_angle, expected):
    assert rl.compute_step1_arm_abducted(arm_angle, abduction_angle) == expected


@pytest.mark.parametrize("angle,expected", [(101, 2), (59, 2), (80, 1)])
def test_compute_step2a(angle, expected):
    assert rl.compute_step2a(angle) == expected


@pytest.mark.parametrize(
    "arm_angle,elbow_angle,out_angle,expected",
    [(150, 30, 60, 0), (100, 30, 40, 1), (100, 30, 60, 0)],
)
def test_compute_step2out(arm_angle, elbow_angle, out_angle, expected):
    assert rl.compute_step2out(arm_angle, elbow_angle, out_angle) == expected


@pytest.mark.parametrize("angle,expected", [(-1, 1), (0, 0), (5, 0)])
def test_compute_step2across(angle, expected):
    assert rl.compute_step2across(angle) == expected


@pytest.mark.parametrize("angle,expected", [(10, 1), (30, 2), (50, 3)])
def test_compute_step3a(angle, expected):
    assert rl.compute_step3a(angle) == expected


@pytest.mark.parametrize("angle,expected", [(5, 1), (20, 2), (30, 3), (-5, 4)])
def test_compute_step9a(angle, expected):
    assert rl.compute_step9a(angle) == expected


@pytest.mark.parametrize("angle", [-4.263256414560601e-14, -3])
def test_compute_step9a_scores_small_negative_flexion_as_neutral(angle):
    assert rl.compute_step9a(angle) == 1


@pytest.mark.parametrize("angle,expected", [(10, 1), (25, 2), (50, 3), (70, 4)])
def test_compute_step10a(angle, expected):
    assert rl.compute_step10a(angle) == expected


def _neutral_ergo_data():
    return SimpleNamespace(
        left_arm_angle=180, right_arm_angle=180,
        left_arm_abduction_angle=0, right_arm_abduction_angle=0,
        left_elbow_angle=90, right_elbow_angle=90,
        left_wrist_angle=0, right_wrist_angle=0,
        left_arm_outline_angle=0, right_arm_outline_angle=0,
        left_arm_midline_angle=90, right_arm_midline_angle=90,
        left_shoulder_angle=0, right_shoulder_angle=0,
        neck_angle=0, neck_frontal_angle=0, neck_bending_angle=90,
        trunk_angle=0, trunk_bending_angle=90, trunk_twisting_angle=0,
        external_load=0, speed=0,
        trunk_valid=True, neck_valid=True, left_arm_valid=True, right_arm_valid=True,
    )


def test_compute_score_returns_a_rula_score_message():
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    score = rl.compute_score(_neutral_ergo_data())
    assert 1 <= score.full <= 7


def test_the_score_is_valid_only_if_every_angle_is_measured():
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    data = _neutral_ergo_data()
    assert rl.compute_score(data).valid
    data.neck_valid = False
    assert not rl.compute_score(data).valid


def test_muscle_use_raises_the_arm_and_the_neck_trunk_scores():
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    data = _neutral_ergo_data()
    still, static = rl.compute_score(data), rl.compute_score(data, muscle_use=1)
    assert static.wrist_arm == still.wrist_arm + 1
    assert static.neck_trunk_leg == still.neck_trunk_leg + 1


@pytest.mark.parametrize("abduction_angle,muscle_use,expected", [
    (95, 0, 6),   # arms raised forward
    (95, 1, 7),   # ... held for a minute
    (170, 0, 7),  # arms raised out to the side
])
def test_bent_posture_with_raised_arms_reaches_rula_7(abduction_angle, muscle_use, expected):
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    data = _neutral_ergo_data()
    data.trunk_angle, data.neck_angle = 54, -30
    data.left_arm_angle = data.right_arm_angle = 80
    data.left_arm_abduction_angle = data.right_arm_abduction_angle = abduction_angle
    assert rl.compute_score(data, muscle_use).full == expected


def _ergo(trunk=0.0, arm=180.0):
    data = _neutral_ergo_data()
    data.trunk_angle, data.left_arm_angle = trunk, arm
    return data


def test_static_posture_after_a_minute_within_the_tolerance():
    static = rl.StaticPosture()
    assert not any(static.update(t, _ergo(trunk=40 + (t % 3))) for t in range(0, 60))
    assert static.update(61, _ergo(trunk=45))


def test_static_posture_restarts_when_the_posture_changes():
    static = rl.StaticPosture()
    for t in range(0, 50):
        static.update(t, _ergo(trunk=40))
    static.update(50, _ergo(trunk=40, arm=90))  # the arm is raised
    assert not static.update(100, _ergo(trunk=40, arm=90))
    assert static.update(111, _ergo(trunk=40, arm=90))


@pytest.mark.parametrize("bending_angle,expected_neck", [(90, 1), (70, 2), (110, 2)])
def test_compute_score_adds_neck_side_bending_on_either_side(bending_angle, expected_neck):
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    data = _neutral_ergo_data()
    data.neck_bending_angle = bending_angle
    assert rl.compute_score(data).neck == expected_neck
