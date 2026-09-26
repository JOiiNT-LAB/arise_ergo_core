from types import SimpleNamespace

import pytest

from lib import rula_lib as rl


@pytest.mark.parametrize("angle,expected", [(100, 4), (60, 3), (30, 2), (-30, 2), (10, 1)])
def test_compute_step1a(angle, expected):
    assert rl.compute_step1a(angle) == expected


@pytest.mark.parametrize("angle,expected", [(97, 1), (120, 1), (96, 0), (0, 0)])
def test_compute_step1_shoulder_raised(angle, expected):
    assert rl.compute_step1_shoulder_raised(angle) == expected


@pytest.mark.parametrize(
    "arm_angle,abduction_angle,expected",
    [(140, 10, 1), (150, 10, 0), (140, 20, 0)],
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
    )


def test_compute_score_returns_a_rula_score_message():
    pytest.importorskip("hri_ergonomics_msgs", reason="requires the built hri_ergonomics_msgs ROS interfaces")
    score = rl.compute_score(_neutral_ergo_data())
    assert 1 <= score.full <= 7
