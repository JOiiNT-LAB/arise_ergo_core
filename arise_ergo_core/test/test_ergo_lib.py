import pytest

from arise_ergo_core.lib import ergo_lib


def test_project_vector_on_plane_removes_normal_component():
    result = ergo_lib.project_vector_on_plane([1, 1, 1], [0, 0, 1])
    assert result.tolist() == [1, 1, 0]


def test_project_vector_on_plane_vector_already_on_plane():
    result = ergo_lib.project_vector_on_plane([1, 1, 0], [0, 0, 1])
    assert result.tolist() == [1, 1, 0]


def test_angle_between_perpendicular_vectors():
    assert ergo_lib.angle([1, 0, 0], [0, 1, 0]) == pytest.approx(90.0)


def test_angle_between_identical_vectors_is_zero():
    assert ergo_lib.angle([1, 2, 3], [1, 2, 3]) == pytest.approx(0.0)


def test_angle_between_opposite_vectors_is_180():
    assert ergo_lib.angle([1, 0, 0], [-1, 0, 0]) == pytest.approx(180.0)


def test_angle_raises_on_zero_vector():
    with pytest.raises(ValueError):
        ergo_lib.angle([0, 0, 0], [1, 0, 0])


def test_angle_returns_default_for_a_vanished_projection():
    # Arm hanging along the spine: its projection on the transverse plane is zero.
    spine = [0.0, 0.0, 1.0]
    arm = [0.0, 0.0, -0.3]
    projected = ergo_lib.project_vector_on_plane(arm, spine)
    assert ergo_lib.angle(projected, [0.0, -1.0, 0.0], default=90.0) == 90.0


def test_angle_without_default_still_rejects_zero_vectors():
    with pytest.raises(ValueError):
        ergo_lib.angle([0.0, 0.0, 0.0], [1.0, 0.0, 0.0])


def test_angle_default_is_ignored_when_the_angle_is_defined():
    assert ergo_lib.angle([1.0, 0.0, 0.0], [0.0, 1.0, 0.0], default=0.0) == pytest.approx(90.0)
