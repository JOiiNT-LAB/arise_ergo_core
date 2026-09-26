"""ROS4HRI (REP-155) naming and body-tracking helpers, free of ROS imports.

Taken from the standard, as produced by hri_body_detect: body ids come from
/humans/bodies/tracked, and the tf frames of a body are body_<id> (root) and
<link>_<id> (one per URDF link).

Our extension, not part of REP-155 (hri_msgs has no ergonomic messages): the
ergonomic topics (ergo_data, rula_score, reba_score, ergo_alert, ergo_advice)
are published in the body namespace, /humans/bodies/<body_id>/, next to the
standard sub-topics (skeleton2d, joint_states, roi...). Body ids are transient
tracks; moving these topics to /humans/persons/<person_id>/ would need a person
manager (e.g. hri_person_manager) in the pipeline.
"""

TRACKED_TOPIC = "/humans/bodies/tracked"

ERGO_DATA = "ergo_data"
RULA_SCORE = "rula_score"
REBA_SCORE = "reba_score"
ERGO_ALERT = "ergo_alert"
ERGO_ADVICE = "ergo_advice"

ENTITY_PREFIX = "urn:ngsi-ld:ErgoData:"


def body_topic(body_id, name):
    """e.g. body_topic("a1b2c", "ergo_data") -> /humans/bodies/a1b2c/ergo_data"""
    return f"/humans/bodies/{body_id}/{name}"


def body_frame(body_id):
    """Root tf frame of a body, as broadcast by hri_body_detect."""
    return f"body_{body_id}"


def link_frame(link, body_id):
    """tf frame of one URDF link of a body, e.g. l_elbow_a1b2c."""
    return f"{link}_{body_id}"


def entity_id(body_id):
    """NGSI-LD entity id holding the ergonomic data of one body."""
    return f"{ENTITY_PREFIX}{body_id}"


class TrackedBodies:
    """Keeps the set of tracked body ids, with a grace period before removal.

    A detector can miss a body for a frame or two; without the grace period
    every node would tear down and recreate that body's publishers and
    subscriptions at frame rate. A body is dropped only after it has been
    absent from /humans/bodies/tracked for `removal_timeout` seconds.
    """

    def __init__(self, removal_timeout=2.0):
        self.removal_timeout = removal_timeout
        self.last_seen = {}

    @property
    def ids(self):
        return set(self.last_seen)

    def update(self, ids, now):
        """Feed one /humans/bodies/tracked message; returns (added, removed)."""
        ids = {i for i in ids if i}
        added = sorted(ids - set(self.last_seen))
        for body_id in ids:
            self.last_seen[body_id] = now
        removed = sorted(b for b, t in self.last_seen.items()
                         if b not in ids and now - t > self.removal_timeout)
        for body_id in removed:
            del self.last_seen[body_id]
        return added, removed
