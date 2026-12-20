import pytest

from arise_ergo_core.lib import alert_lib


@pytest.mark.parametrize("score,expected", [
    (1, alert_lib.LEVEL_OK),
    (4, alert_lib.LEVEL_OK),
    (5, alert_lib.LEVEL_WARNING),
    (6, alert_lib.LEVEL_WARNING),
    (7, alert_lib.LEVEL_CRITICAL),
    (9, alert_lib.LEVEL_CRITICAL),
])
def test_classify_alert_level_default_thresholds(score, expected):
    assert alert_lib.classify_alert_level(score, warning_threshold=5, critical_threshold=7) == expected


def test_classify_alert_level_respects_custom_thresholds():
    assert alert_lib.classify_alert_level(3, warning_threshold=3, critical_threshold=4) == alert_lib.LEVEL_WARNING
    assert alert_lib.classify_alert_level(2, warning_threshold=3, critical_threshold=4) == alert_lib.LEVEL_OK


def test_all_levels_have_a_description():
    for level in (alert_lib.LEVEL_OK, alert_lib.LEVEL_WARNING, alert_lib.LEVEL_CRITICAL):
        assert level in alert_lib.LEVEL_DESCRIPTIONS
