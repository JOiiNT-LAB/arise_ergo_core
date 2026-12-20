import json
from types import SimpleNamespace

import pytest

from arise_ergo_core.lib import advisor_lib, alert_lib


def make_rula(upper_arm=1, trunk=1, neck=1, lower_arm=1, wrist=1, leg=1):
    return SimpleNamespace(upper_arm=upper_arm, trunk=trunk, neck=neck,
                           lower_arm=lower_arm, wrist=wrist, leg=leg)


def make_ergo(**overrides):
    # Neutral standing: arms hanging (180 = at rest in the pipeline convention).
    fields = dict(left_arm_angle=180.0, right_arm_angle=180.0, trunk_angle=0.0,
                  trunk_twisting_angle=0.0, neck_angle=0.0, left_elbow_angle=5.0,
                  right_elbow_angle=5.0, left_wrist_angle=0.0, right_wrist_angle=0.0)
    fields.update(overrides)
    return SimpleNamespace(**fields)


def test_top_contributors_ranks_by_normalised_severity():
    # trunk 4/6 -> 0.6, lower arm 2/3 -> 0.5, upper arm 2/6 -> 0.2
    rula = make_rula(upper_arm=2, trunk=4, lower_arm=2)
    contributors = advisor_lib.top_contributors(rula, make_ergo(trunk_angle=45.0))
    assert [c["segment"] for c in contributors] == ["trunk", "lower_arm", "upper_arm"]
    assert contributors[0]["angles"]["flexion_deg"] == 45.0


def test_top_contributors_skips_segments_at_minimum_and_respects_limit():
    assert advisor_lib.top_contributors(make_rula(), make_ergo()) == []
    rula = make_rula(upper_arm=3, trunk=3, neck=3, lower_arm=2)
    assert len(advisor_lib.top_contributors(rula, make_ergo(), limit=2)) == 2


def test_top_contributors_reports_arm_flexion_from_rest():
    rula = make_rula(upper_arm=3)
    contributors = advisor_lib.top_contributors(rula, make_ergo(left_arm_angle=120.0))
    assert contributors[0]["angles"]["left_flexion_deg"] == 60.0


def test_build_messages_carries_scores_and_language():
    contributors = advisor_lib.top_contributors(make_rula(trunk=4), make_ergo(trunk_angle=45.0))
    messages = advisor_lib.build_messages(alert_lib.LEVEL_WARNING, 6, contributors, "it")
    assert messages[0]["role"] == "system" and "Italian" in messages[0]["content"]
    case = json.loads(messages[1]["content"])
    assert case["rula_score"] == 6
    assert case["main_contributors"][0]["label"] == "trunk"


def test_build_request_asks_for_json_without_streaming():
    payload = advisor_lib.build_request("m", [{"role": "user", "content": "x"}])
    assert payload["format"] == "json" and payload["stream"] is False


def test_parse_response_valid():
    content = json.dumps({"explanation": "Trunk bent.", "recommendation": "Raise the table."})
    assert advisor_lib.parse_response({"message": {"content": content}}) == \
        ("Trunk bent.", "Raise the table.")


@pytest.mark.parametrize("response", [
    {},
    {"message": {"content": "not json"}},
    {"message": {"content": json.dumps({"explanation": "only one key"})}},
    {"message": {"content": json.dumps({"explanation": " ", "recommendation": "x"})}},
    {"message": {"content": json.dumps(["a", "b"])}},
])
def test_parse_response_rejects_unusable_answers(response):
    assert advisor_lib.parse_response(response) is None


@pytest.mark.parametrize("language,word", [("en", "trunk"), ("it", "tronco")])
def test_fallback_advice_names_worst_segment(language, word):
    contributors = advisor_lib.top_contributors(make_rula(trunk=4, neck=2), make_ergo())
    explanation, recommendation = advisor_lib.fallback_advice(
        alert_lib.LEVEL_WARNING, 6, contributors, language)
    assert word in explanation and "6/7" in explanation
    assert recommendation.endswith(".")


def test_fallback_advice_without_contributors_and_unknown_language():
    explanation, recommendation = advisor_lib.fallback_advice(
        alert_lib.LEVEL_CRITICAL, 7, [], "de")
    assert "critical" in explanation and recommendation
