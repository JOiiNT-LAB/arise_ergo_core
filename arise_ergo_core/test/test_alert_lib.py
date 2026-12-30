from pathlib import Path

import pytest

from arise_ergo_core.lib import alert_lib


@pytest.mark.parametrize("score,expected", [
    (1, alert_lib.LEVEL_OK),
    (4, alert_lib.LEVEL_OK),
    (5, alert_lib.LEVEL_WARNING),
    (6, alert_lib.LEVEL_CRITICAL),
    (7, alert_lib.LEVEL_CRITICAL),
])
def test_classify_alert_level_default_thresholds(score, expected):
    assert alert_lib.classify_alert_level(score) == expected


def test_default_thresholds_are_warning_5_critical_6():
    # CRITICAL at 6, not RULA's 7: wrist, shoulder raise and load are not measured.
    assert (alert_lib.WARNING_THRESHOLD, alert_lib.CRITICAL_THRESHOLD) == (5, 6)


def test_ergo_alert_node_declares_the_lib_defaults():
    # The node must not carry its own numbers: the thresholds live only in alert_lib.
    source = (Path(alert_lib.__file__).parents[1] / 'ergo_alert_node.py').read_text()
    assert "declare_parameter('warning_threshold', alert_lib.WARNING_THRESHOLD)" in source
    assert "declare_parameter('critical_threshold', alert_lib.CRITICAL_THRESHOLD)" in source


def test_classify_alert_level_respects_custom_thresholds():
    assert alert_lib.classify_alert_level(3, warning_threshold=3, critical_threshold=4) == alert_lib.LEVEL_WARNING
    assert alert_lib.classify_alert_level(2, warning_threshold=3, critical_threshold=4) == alert_lib.LEVEL_OK


def test_all_levels_have_a_description():
    for level in (alert_lib.LEVEL_OK, alert_lib.LEVEL_WARNING, alert_lib.LEVEL_CRITICAL):
        assert level in alert_lib.LEVEL_DESCRIPTIONS


@pytest.mark.parametrize("previous,current,stop", [
    (alert_lib.LEVEL_OK, alert_lib.LEVEL_CRITICAL, True),
    (alert_lib.LEVEL_WARNING, alert_lib.LEVEL_CRITICAL, True),
    (alert_lib.LEVEL_OK, alert_lib.LEVEL_WARNING, False),
    (alert_lib.LEVEL_CRITICAL, alert_lib.LEVEL_WARNING, False),
    (alert_lib.LEVEL_CRITICAL, alert_lib.LEVEL_OK, False),
])
def test_robot_reaction_stops_only_on_entering_critical(previous, current, stop):
    assert alert_lib.robot_reaction(previous, current) == (stop, alert_lib.ROBOT_NOTICES[current])


def test_robot_reaction_is_silent_when_the_level_does_not_change():
    for level in alert_lib.ROBOT_NOTICES:
        assert alert_lib.robot_reaction(level, level) == (False, None)


def test_robot_speed_scale_is_full_only_when_ok():
    assert alert_lib.robot_speed_scale(alert_lib.LEVEL_OK, 0.5) == 1.0
    assert alert_lib.robot_speed_scale(alert_lib.LEVEL_WARNING, 0.5) == 0.5
    assert alert_lib.robot_speed_scale(alert_lib.LEVEL_CRITICAL, 0.5) == 0.5


def test_body_lost_while_critical_keeps_the_robot_slow_until_someone_is_seen_again():
    worst = alert_lib.WorstLevel()
    worst.report('a', alert_lib.LEVEL_CRITICAL)
    worst.report('b', alert_lib.LEVEL_OK)
    worst.remove('a')
    assert worst.current == alert_lib.LEVEL_WARNING
    worst.report('b', alert_lib.LEVEL_WARNING)
    worst.report('b', alert_lib.LEVEL_OK)  # b was already in view: says nothing about a
    assert worst.current == alert_lib.LEVEL_WARNING
    worst.report('a2', alert_lib.LEVEL_CRITICAL)
    assert worst.current == alert_lib.LEVEL_CRITICAL  # stops again
    worst.report('a2', alert_lib.LEVEL_OK)
    assert worst.current == alert_lib.LEVEL_OK


def test_body_lost_while_ok_or_before_any_alert_does_not_slow_the_robot():
    worst = alert_lib.WorstLevel()
    worst.report('a', alert_lib.LEVEL_OK)
    worst.remove('a')
    worst.remove('never_reported')
    assert worst.current == alert_lib.LEVEL_OK


@pytest.mark.parametrize("level,valid,last,expected", [
    (alert_lib.LEVEL_OK, True, alert_lib.LEVEL_CRITICAL, alert_lib.LEVEL_OK),
    (alert_lib.LEVEL_OK, False, alert_lib.LEVEL_CRITICAL, alert_lib.LEVEL_CRITICAL),
    (alert_lib.LEVEL_CRITICAL, False, alert_lib.LEVEL_OK, alert_lib.LEVEL_CRITICAL),
    (alert_lib.LEVEL_OK, False, None, None),
    (alert_lib.LEVEL_WARNING, False, None, alert_lib.LEVEL_WARNING),
    (alert_lib.LEVEL_OK, True, None, alert_lib.LEVEL_OK),
])
def test_a_score_not_valid_never_lowers_the_level(level, valid, last, expected):
    assert alert_lib.next_level(level, valid, last) == expected


def test_no_data_from_the_detector_slows_the_robot_even_if_everybody_was_ok():
    worst = alert_lib.WorstLevel()
    worst.report('a', alert_lib.LEVEL_OK)
    worst.blind = True
    assert worst.current == alert_lib.LEVEL_WARNING
    worst.blind = False
    assert worst.current == alert_lib.LEVEL_OK
