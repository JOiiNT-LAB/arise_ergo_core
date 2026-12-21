from arise_ergo_core.lib import orion_lib


def test_prefixed_attributes_flattens_under_the_prefix():
    values = {"full": 5, "neck": 2, "left_upper_arm": 3}
    assert orion_lib.prefixed_attributes(orion_lib.RULA_PREFIX, values) == {
        "rula_full": 5, "rula_neck": 2, "rula_left_upper_arm": 3}


def test_prefixed_attributes_drops_header_and_repeated_rula_score():
    values = {"header": object(), "level": 1, "description": "x", "rula_score": 5}
    assert orion_lib.prefixed_attributes(orion_lib.ALERT_PREFIX, values) == {
        "alert_level": 1, "alert_description": "x"}


def test_latest_scores_keeps_the_last_value_of_each_attribute():
    scores = orion_lib.LatestScores()
    scores.update("a", {"rula_full": 3, "reba_full": 2})
    scores.update("a", {"rula_full": 5})
    assert scores.get("a") == {"rula_full": 5, "reba_full": 2}


def test_latest_scores_are_kept_per_body():
    scores = orion_lib.LatestScores()
    scores.update("a", {"rula_full": 3})
    scores.update("b", {"rula_full": 7})
    assert scores.get("a") == {"rula_full": 3}
    assert scores.get("b") == {"rula_full": 7}
    assert scores.get("unknown") == {}


def test_latest_scores_get_returns_a_copy():
    scores = orion_lib.LatestScores()
    scores.update("a", {"rula_full": 3})
    scores.get("a")["rula_full"] = 99
    assert scores.get("a") == {"rula_full": 3}


def test_latest_scores_drop_forgets_a_body():
    scores = orion_lib.LatestScores()
    scores.update("a", {"rula_full": 3})
    scores.drop("a")
    scores.drop("never-seen")
    assert scores.get("a") == {}


def test_out_of_view_clears_in_view_and_every_validity_flag():
    update = orion_lib.out_of_view()
    assert set(update) == set(orion_lib.VALIDITY_FIELDS) | {"in_view"}
    assert not any(update.values())


def test_text_and_flag_fields_are_ergodata_fields():
    import pathlib
    msg = (pathlib.Path(orion_lib.__file__).resolve().parents[3]
           / "arise_ergo_msgs" / "msg" / "ErgoData.msg").read_text()
    for field in orion_lib.TEXTS:
        assert f"string {field}" in msg
    for field in orion_lib.FLAGS:
        assert f"bool {field}" in msg
