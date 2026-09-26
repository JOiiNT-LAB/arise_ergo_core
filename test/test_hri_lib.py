from lib import hri_lib


def test_names_follow_ros4hri_conventions():
    assert hri_lib.body_topic("a1b2c", hri_lib.ERGO_DATA) == "/humans/bodies/a1b2c/ergo_data"
    assert hri_lib.body_frame("a1b2c") == "body_a1b2c"
    assert hri_lib.link_frame("l_elbow", "a1b2c") == "l_elbow_a1b2c"
    assert hri_lib.entity_id("default") == "urn:ngsi-ld:ErgoData:default"


def test_tracked_bodies_reports_new_ids_once():
    tracked = hri_lib.TrackedBodies(removal_timeout=2.0)
    assert tracked.update(["a", "b"], now=0.0) == (["a", "b"], [])
    assert tracked.update(["a", "b"], now=0.1) == ([], [])
    assert tracked.update(["a", "b", "c"], now=0.2) == (["c"], [])


def test_tracked_bodies_waits_the_grace_period_before_removing():
    tracked = hri_lib.TrackedBodies(removal_timeout=2.0)
    tracked.update(["a", "b"], now=0.0)
    # "b" missed for a short while: still tracked, no churn
    assert tracked.update(["a"], now=1.0) == ([], [])
    assert tracked.update(["a", "b"], now=1.5) == ([], [])
    # "b" gone for longer than the timeout
    assert tracked.update(["a"], now=3.0) == ([], [])
    assert tracked.update(["a"], now=3.6) == ([], ["b"])
    assert tracked.ids == {"a"}


def test_tracked_bodies_empty_list_and_empty_ids():
    tracked = hri_lib.TrackedBodies(removal_timeout=0.5)
    tracked.update(["a"], now=0.0)
    assert tracked.update([], now=1.0) == ([], ["a"])
    assert tracked.update([""], now=1.1) == ([], [])
