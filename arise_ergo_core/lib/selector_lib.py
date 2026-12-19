"""Picks the one body to follow out of the ids on /humans/bodies/tracked, free of ROS imports.

hri_body_detect follows several people and changes a person's id whenever the tracker
loses and finds them again. When the pipeline must follow a single person (the operator
in front of the camera), the selector keeps that choice stable: it stays on the same id
for as long as the body is tracked and, once it is gone for longer than `switch_timeout`,
moves to the body nearest to the camera. The tf frames of the bodies do not all arrive
at the same moment, so a choice is made only after the candidates have been there for
`settle_time`.
"""



class BodySelector:

    def __init__(self, switch_timeout=2.0, settle_time=0.5):
        self.switch_timeout = switch_timeout
        self.settle_time = settle_time
        self.current = None
        self.last_seen = 0.0
        self.waiting_since = None   # first message with a candidate, while choosing

    def update(self, ids, distances, now):
        """One /humans/bodies/tracked message; returns the selected id, or None.

        `distances` maps a body id to its distance from the camera. A body whose
        distance is not known yet (its tf is not there) is not a candidate: picking
        it would lock the choice on an arbitrary id, so the selector waits for it.
        """
        ids = {i for i in ids if i}
        if self.current in ids:
            self.last_seen = now
            return self.current
        if self.current is not None and now - self.last_seen <= self.switch_timeout:
            return self.current       # lost for a moment: do not jump to someone else
        self.current = None
        candidates = [i for i in ids if i in distances]
        if not candidates:
            self.waiting_since = None
            return None
        if self.waiting_since is None:
            self.waiting_since = now
        if now - self.waiting_since < self.settle_time:
            return None
        self.current = min(candidates, key=lambda i: (distances[i], i))
        self.last_seen = now
        self.waiting_since = None
        return self.current
