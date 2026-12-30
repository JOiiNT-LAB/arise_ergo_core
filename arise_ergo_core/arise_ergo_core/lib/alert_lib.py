LEVEL_OK = 0
LEVEL_WARNING = 1
LEVEL_CRITICAL = 2

LEVEL_DESCRIPTIONS = {
    LEVEL_OK: "RULA score within acceptable limits",
    LEVEL_WARNING: "RULA score elevated: further investigation recommended",
    LEVEL_CRITICAL: "RULA score critical: intervene immediately",
}

# Default RULA thresholds of ergo_alert, the only place they are set.
# WARNING at 5 is RULA's "investigate further and change soon".
# CRITICAL at 6, not RULA's 7 ("investigate and change immediately"): the wrist is
# not measured (wrist angle 0, twist 1), nor shoulder raise or external load, so the
# arm part of RULA rarely gets high enough for a 7. Pending review by an
# ergonomist (docs/PIANO-v2.md).
WARNING_THRESHOLD = 5
CRITICAL_THRESHOLD = 6


def classify_alert_level(rula_score, warning_threshold=WARNING_THRESHOLD,
                         critical_threshold=CRITICAL_THRESHOLD):
    """Maps a RULA score (1-7) to a 3-state alert level."""
    if rula_score >= critical_threshold:
        return LEVEL_CRITICAL
    if rula_score >= warning_threshold:
        return LEVEL_WARNING
    return LEVEL_OK


def next_level(level, valid, last):
    """Alert level of a body after a sample of level `level`, given its `last` one.

    An angle that is not measured reads as upright, so the score of a sample that is not
    valid is a lower bound: it can raise the level, never lower it. None: not known yet.
    """
    if valid:
        return level
    if last is None:
        return level if level != LEVEL_OK else None
    return max(level, last)


# What ergo_robot_reaction tells the operator when the worst level of the bodies changes.
ROBOT_NOTICES = {
    LEVEL_OK: "Posture back within limits.",
    LEVEL_WARNING: "Posture elevated: robot slowed down, adjust your position.",
    LEVEL_CRITICAL: "Posture critical: robot stopped. Ask the robot to take the part.",
}


LOST_NOTICE = "Person out of view after a bad posture: robot kept slow."
NOT_STOPPED_NOTICE = "Posture critical, but the robot has NOT stopped: keep clear of it."
NOT_SLOWED_NOTICE = "The robot has NOT slowed down: keep clear of it."
BLIND_NOTICE = "No data from the camera: robot kept slow."


class WorstLevel:
    """Worst alert level among the bodies, for the robot.

    A body lost while not OK counts as WARNING until a newly seen body reports its
    level: losing sight of someone does not mean their posture improved. WARNING and
    not CRITICAL, so that the robot stops again if they come back still CRITICAL.
    `blind` (nothing comes from the detector) counts as WARNING too, whoever was in view.
    """

    # shortcut: if the person has really left, the robot stays slow until someone else is
    # seen; add an operator reset if that gets in the way.

    def __init__(self):
        self.levels = {}
        self.lost_unsafe = False
        self.blind = False

    def report(self, body_id, level):
        if body_id not in self.levels:  # detectors give a returning person a new id
            self.lost_unsafe = False
        self.levels[body_id] = level

    def remove(self, body_id):
        if self.levels.pop(body_id, LEVEL_OK) != LEVEL_OK:
            self.lost_unsafe = True

    @property
    def current(self):
        return max([LEVEL_WARNING if self.lost_unsafe or self.blind else LEVEL_OK,
                    *self.levels.values()])


def robot_reaction(previous, current):
    """(stop the robot?, notice or None) when the worst level goes from `previous` to `current`.

    Stops only on entering CRITICAL, so a level that stays CRITICAL does not stop
    again a sequence the operator has restarted on purpose.
    """
    if current == previous:
        return False, None
    return current == LEVEL_CRITICAL, ROBOT_NOTICES[current]


def robot_speed_scale(level, warning_scale):
    """Speed factor for the robot: full speed only when OK.

    CRITICAL keeps it slow, so a sequence restarted after the stop starts slowly.
    """
    return 1.0 if level == LEVEL_OK else warning_scale
