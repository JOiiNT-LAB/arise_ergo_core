from types import SimpleNamespace

import pytest

from arise_ergo_core.lib import reba_lib as rb


@pytest.mark.parametrize("angle,expected", [
    (0, 1), (-4.263256414560601e-14, 1), (-3, 1), (20, 1), (21, 2), (-5, 2)])
def test_compute_neck_position(angle, expected):
    assert rb.compute_neck_position(angle) == expected


def test_compute_neck_score_adds_twist_or_bend_adjustment():
    assert rb.compute_neck_score(10, bending_angle=90) == 1
    assert rb.compute_neck_score(10, bending_angle=70) == 2
    assert rb.compute_neck_score(30, bending_angle=70) == 3


@pytest.mark.parametrize("angle,expected", [(0, 1), (4, 1), (10, 2), (30, 3), (70, 4)])
def test_compute_trunk_position(angle, expected):
    assert rb.compute_trunk_position(angle) == expected


def test_compute_trunk_score_adds_twist_or_bend_adjustment():
    assert rb.compute_trunk_score(0, bending_angle=90, twisting_angle=0) == 1
    assert rb.compute_trunk_score(0, bending_angle=90, twisting_angle=10) == 2
    assert rb.compute_trunk_score(70, bending_angle=90, twisting_angle=10) == 5  # clamped to max


@pytest.mark.parametrize("angle,expected", [(0, 1), (20, 1), (-25, 2), (30, 2), (60, 3), (100, 4)])
def test_compute_upper_arm_position(angle, expected):
    assert rb.compute_upper_arm_position(angle) == expected


@pytest.mark.parametrize("angle,expected", [(0, 1), (15, 1), (16, 2), (-16, 2)])
def test_compute_wrist_score(angle, expected):
    assert rb.compute_wrist_score(angle) == expected


def _neutral_ergo_data():
    return SimpleNamespace(
        left_arm_angle=180, right_arm_angle=180,
        left_arm_abduction_angle=0, right_arm_abduction_angle=0,
        left_elbow_angle=90, right_elbow_angle=90,
        left_wrist_angle=0, right_wrist_angle=0,
        neck_angle=0, neck_bending_angle=90,
        trunk_angle=0, trunk_bending_angle=90, trunk_twisting_angle=0,
        left_shoulder_angle=0, right_shoulder_angle=0,
        external_load=0,
    )


def test_compute_score_returns_a_reba_score_message():
    pytest.importorskip("arise_ergo_msgs", reason="requires the built arise_ergo_msgs ROS interfaces")
    score = rb.compute_score(_neutral_ergo_data())
    assert 1 <= score.full <= 15


def test_table_a_legs_1_as_in_the_published_worksheet():
    # The only legs score used today. Rows: neck 1-3; columns: trunk 1-5.
    assert rb.TABLE_A[:, :, 0].tolist() == [[1, 2, 2, 3, 4], [1, 3, 4, 5, 6], [3, 4, 5, 6, 7]]
