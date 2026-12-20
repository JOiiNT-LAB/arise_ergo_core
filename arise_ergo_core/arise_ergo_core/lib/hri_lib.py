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
# Ids filtered down to the one body to follow (body_selector, single_body mode).
SELECTED_TOPIC = "/humans/bodies/selected"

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

    A tracker can also emit ids that live for a fraction of a second (a brief
    false detection, or a track reborn under a new id). `min_age` keeps such an
    id pending: it is reported as added only once it has been present for
    `min_age` seconds, and a pending id that disappears is forgotten without
    ever being reported. The default 0 reports every id at its first sight.
    """

    def __init__(self, removal_timeout=2.0, min_age=0.0):
        self.removal_timeout = removal_timeout
        self.min_age = min_age
        self.last_seen = {}   # confirmed bodies
        self.pending = {}     # id -> (first seen, last seen), not yet confirmed

    @property
    def ids(self):
        return set(self.last_seen)

    def update(self, ids, now):
        """Feed one /humans/bodies/tracked message; returns (added, removed)."""
        ids = {i for i in ids if i}
        added = []
        for body_id in sorted(ids):
            if body_id in self.last_seen:
                self.last_seen[body_id] = now
                continue
            first = self.pending.get(body_id, (now, now))[0]
            if now - first >= self.min_age:
                self.pending.pop(body_id, None)
                self.last_seen[body_id] = now
                added.append(body_id)
            else:
                self.pending[body_id] = (first, now)
        for body_id in [b for b, (_, last) in self.pending.items()
                        if b not in ids and now - last > self.removal_timeout]:
            del self.pending[body_id]
        removed = sorted(b for b, t in self.last_seen.items()
                         if b not in ids and now - t > self.removal_timeout)
        for body_id in removed:
            del self.last_seen[body_id]
        return added, removed
