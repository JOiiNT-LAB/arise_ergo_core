from hri_msgs.msg import IdsList
from arise_ergo_core.lib import hri_lib


class BodyTracker:
    """Follows /humans/bodies/tracked and calls back when bodies appear or leave.

    Every ergonomic node uses it to create, per body, the publishers and
    subscriptions under /humans/bodies/<body_id>/ and to destroy them when the
    body is gone (after the grace period of hri_lib.TrackedBodies).

    A new id is only acted upon once it has been tracked for `body_min_age`
    seconds (node parameter, default 1.0), so ids that live for a fraction of a
    second do not create topics, and Orion entities, for people that were never
    really there. Set it to 0 to react to every id at its first sight.

    The detector publishes the ids only when an image arrives, an empty list if it sees
    nobody. A timer drops the bodies also when the messages stop (camera unplugged,
    detector down), and `silent` tells that situation from a view with nobody in it.

    The ids come from `tracked_topic` (node parameter, default
    /humans/bodies/tracked); in single_body mode that is /humans/bodies/selected,
    the one id picked by body_selector.
    """

    def __init__(self, node, on_added, on_removed, removal_timeout=2.0):
        self.node = node
        self.on_added = on_added
        self.on_removed = on_removed
        if not node.has_parameter('body_min_age'):
            node.declare_parameter('body_min_age', 1.0)
        min_age = node.get_parameter('body_min_age').value
        if not node.has_parameter('tracked_topic'):
            node.declare_parameter('tracked_topic', hri_lib.TRACKED_TOPIC)
        topic = node.get_parameter('tracked_topic').value
        self.tracked = hri_lib.TrackedBodies(removal_timeout, min_age)
        self.removal_timeout = removal_timeout
        self.last_message = self._now()
        node.create_subscription(IdsList, topic, self._on_tracked, 1)
        node.create_timer(0.5, lambda: self._update([]))

    @property
    def ids(self):
        return self.tracked.ids

    @property
    def silent(self):
        """True if no list of ids, not even an empty one, has come for removal_timeout."""
        return self._now() - self.last_message > self.removal_timeout

    def _now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def _on_tracked(self, msg):
        self.last_message = self._now()
        self._update(msg.ids)

    def _update(self, ids):
        added, removed = self.tracked.update(ids, self._now())
        for body_id in removed:
            self.node.get_logger().info(f"Body lost: {body_id}")
            self.on_removed(body_id)
        for body_id in added:
            self.node.get_logger().info(f"Body tracked: {body_id}")
            self.on_added(body_id)
