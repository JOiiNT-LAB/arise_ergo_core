"""Attribute naming and merging for the Orion-LD entity of a body, free of ROS imports.

One NGSI-LD entity per body (urn:ngsi-ld:ErgoData:<body_id>) holds, as flat
attributes, the joint angles of ergo_data plus the latest RULA/REBA partial
scores and the alert state. QuantumLeap turns every attribute into a CrateDB
column of the same table, so a dashboard can chart angles and risk together.
"""

from arise_ergo_core.lib.posture_lib import VALIDITY_FIELDS

RULA_PREFIX = "rula"
REBA_PREFIX = "reba"
ALERT_PREFIX = "alert"

# Fields of the score/alert messages that are not attributes of the entity:
# the header (the sample time is the entity update time) and the RULA score
# repeated inside ErgoAlert (already published as rula_full).
_SKIPPED = ("header", "rula_score")

# Boolean fields of ErgoData: the validity flags and in_view.
FLAGS = VALIDITY_FIELDS + ("in_view",)
# Text fields of ErgoData.
TEXTS = ("session_id",)


def out_of_view():
    """Attributes of the last update of a body that is lost: nothing is valid."""
    return dict.fromkeys(FLAGS, False)


def prefixed_attributes(prefix, values):
    """Flatten the fields of one message under a prefix.

    {"full": 5, "neck": 2} with prefix "rula" -> {"rula_full": 5, "rula_neck": 2}
    """
    return {f"{prefix}_{name}": value for name, value in values.items()
            if name not in _SKIPPED}


class LatestScores:
    """Latest score/alert attributes of every body.

    The scores arrive on their own topics, but Orion should get a single update
    per ergo_data sample (every update is a notification and a CrateDB row). The
    bridge therefore keeps the last values here and merges them into each sample;
    a score can be at most one calculation cycle older than the angles it sits
    next to.
    """

    def __init__(self):
        self.by_body = {}

    def update(self, body_id, attributes):
        self.by_body.setdefault(body_id, {}).update(attributes)

    def get(self, body_id):
        return dict(self.by_body.get(body_id, {}))

    def drop(self, body_id):
        self.by_body.pop(body_id, None)
