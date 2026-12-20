from arise_ergo_core.lib.selector_lib import BodySelector


def test_picks_the_nearest_body():
    selector = BodySelector(settle_time=0.0)
    assert selector.update(["a", "b"], {"a": 3.0, "b": 1.5}, now=0.0) == "b"


def test_nothing_tracked_selects_nothing():
    selector = BodySelector(settle_time=0.0)
    assert selector.update([], {}, now=0.0) is None
    assert selector.update([""], {}, now=0.1) is None


def test_stays_on_the_same_body_even_if_another_gets_nearer():
    selector = BodySelector(settle_time=0.0)
    selector.update(["a", "b"], {"a": 3.0, "b": 1.5}, now=0.0)
    assert selector.update(["a", "b"], {"a": 1.0, "b": 2.0}, now=1.0) == "b"


def test_keeps_the_body_through_a_short_loss():
    selector = BodySelector(switch_timeout=2.0, settle_time=0.0)
    selector.update(["a"], {"a": 2.0}, now=0.0)
    assert selector.update(["b"], {"b": 1.0}, now=1.0) == "a"
    assert selector.update([], {}, now=1.5) == "a"
    assert selector.update(["a", "b"], {"a": 2.0, "b": 1.0}, now=1.8) == "a"


def test_switches_to_the_nearest_after_the_timeout():
    selector = BodySelector(switch_timeout=2.0, settle_time=0.0)
    selector.update(["a"], {"a": 2.0}, now=0.0)
    assert selector.update(["b", "c"], {"b": 3.0, "c": 1.0}, now=2.5) == "c"


def test_goes_empty_when_the_body_is_gone_and_nobody_else_is_there():
    selector = BodySelector(switch_timeout=2.0, settle_time=0.0)
    selector.update(["a"], {"a": 2.0}, now=0.0)
    assert selector.update([], {}, now=1.0) == "a"
    assert selector.update([], {}, now=2.5) is None


def test_waits_for_a_distance_before_choosing():
    selector = BodySelector(settle_time=0.0)
    assert selector.update(["a", "b"], {}, now=0.0) is None
    assert selector.update(["a", "b"], {"b": 4.0}, now=0.1) == "b"
    assert selector.update(["a", "b"], {"a": 1.0, "b": 4.0}, now=0.2) == "b"


def test_settle_time_lets_every_candidate_get_its_distance_first():
    selector = BodySelector(settle_time=0.5)
    assert selector.update(["a", "b"], {"a": 2.6}, now=0.0) is None
    assert selector.update(["a", "b"], {"a": 2.6, "b": 2.5}, now=0.3) is None
    assert selector.update(["a", "b"], {"a": 2.6, "b": 2.5}, now=0.6) == "b"
