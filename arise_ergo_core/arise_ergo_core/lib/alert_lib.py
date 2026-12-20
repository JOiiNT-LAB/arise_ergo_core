LEVEL_OK = 0
LEVEL_WARNING = 1
LEVEL_CRITICAL = 2

LEVEL_DESCRIPTIONS = {
    LEVEL_OK: "RULA score within acceptable limits",
    LEVEL_WARNING: "RULA score elevated: further investigation recommended",
    LEVEL_CRITICAL: "RULA score critical: intervene immediately",
}


def classify_alert_level(rula_score, warning_threshold, critical_threshold):
    """Maps a RULA score (1-7) to a 3-state alert level."""
    if rula_score >= critical_threshold:
        return LEVEL_CRITICAL
    if rula_score >= warning_threshold:
        return LEVEL_WARNING
    return LEVEL_OK
