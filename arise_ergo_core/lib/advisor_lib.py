"""Turns a RULA alert into a short explanation and a corrective recommendation.

The LLM is only used to phrase the text: it receives the scores already computed
by rula_lib and must not recompute or change them. Every function here is plain
Python (no ROS, no HTTP) so the logic can be unit-tested without a model; when the
model is unreachable or returns something unusable, `fallback_advice` produces a
deterministic text from the same inputs.
"""

import json

from arise_ergo_core.lib import alert_lib

# RULA partial score -> (maximum value on the worksheet, readable label, how to
# read the posture angles behind it). The angle extractors convert the
# pipeline's conventions into the ones an ergonomist expects, e.g. arm angles are
# 180 at rest in ErgoData but reported here as flexion from rest.
SEGMENTS = [
    ("upper_arm", 6, "upper arm", lambda e: {
        "left_flexion_deg": 180.0 - e.left_arm_angle,
        "right_flexion_deg": 180.0 - e.right_arm_angle,
    }),
    ("trunk", 6, "trunk", lambda e: {
        "flexion_deg": e.trunk_angle,
        "twisting_deg": e.trunk_twisting_angle,
    }),
    ("neck", 6, "neck", lambda e: {
        "flexion_deg": e.neck_angle,
    }),
    ("lower_arm", 3, "lower arm", lambda e: {
        "left_elbow_deg": e.left_elbow_angle,
        "right_elbow_deg": e.right_elbow_angle,
    }),
    ("wrist", 4, "wrist", lambda e: {
        "left_deg": e.left_wrist_angle,
        "right_deg": e.right_wrist_angle,
    }),
    ("leg", 2, "legs", lambda e: {}),
]

LANGUAGES = {"en": "English", "it": "Italian"}

RECOMMENDATIONS = {
    "en": {
        "upper_arm": "bring the work closer and lower it so the arms stay below shoulder height",
        "trunk": "raise the work surface or bring the object closer to avoid bending and twisting the trunk",
        "neck": "raise the work or the display to eye level to keep the head upright",
        "lower_arm": "reposition the work so the elbows stay close to 90 degrees",
        "wrist": "keep the wrists straight, using tools or supports if needed",
        "leg": "make sure both feet are supported and the posture is balanced",
    },
    "it": {
        "upper_arm": "avvicina e abbassa il lavoro per tenere le braccia sotto l'altezza delle spalle",
        "trunk": "alza il piano di lavoro o avvicina l'oggetto per evitare di flettere e ruotare il tronco",
        "neck": "porta il lavoro o lo schermo all'altezza degli occhi per tenere la testa dritta",
        "lower_arm": "riposiziona il lavoro in modo che i gomiti restino vicini ai 90 gradi",
        "wrist": "mantieni i polsi dritti, usando attrezzi o supporti se necessario",
        "leg": "assicurati che entrambi i piedi siano in appoggio e la postura sia bilanciata",
    },
}

LEVEL_WORDS = {
    "en": {alert_lib.LEVEL_WARNING: "elevated", alert_lib.LEVEL_CRITICAL: "critical"},
    "it": {alert_lib.LEVEL_WARNING: "elevato", alert_lib.LEVEL_CRITICAL: "critico"},
}

SEGMENT_NAMES_IT = {
    "upper_arm": "braccio", "trunk": "tronco", "neck": "collo",
    "lower_arm": "avambraccio", "wrist": "polso", "leg": "gambe",
}

SYSTEM_PROMPT = (
    "You are an occupational ergonomics assistant on an industrial workstation. "
    "You receive a RULA assessment that has already been computed; never recompute, "
    "change or question the scores. Explain in plain words which body segments cause "
    "the risk, then give one practical corrective action for the worker. "
    "Answer only with a JSON object with the keys \"explanation\" and "
    "\"recommendation\", each at most two short sentences, written in {language}."
)


def top_contributors(rula_msg, ergo_msg, limit=3):
    """Returns the segments that push the RULA score up, worst first.

    Severity is the partial score normalised to 0-1 over its worksheet range, so a
    trunk at 4/6 ranks above a lower arm at 2/3. Segments at their minimum score
    add no risk and are left out.
    """
    contributors = []
    for field, max_score, label, angles in SEGMENTS:
        score = int(getattr(rula_msg, field))
        severity = (score - 1) / (max_score - 1)
        if severity <= 0:
            continue
        contributors.append({
            "segment": field,
            "label": label,
            "score": score,
            "max_score": max_score,
            "severity": round(severity, 2),
            "angles": {k: round(float(v), 1) for k, v in angles(ergo_msg).items()},
        })
    contributors.sort(key=lambda c: c["severity"], reverse=True)
    return contributors[:limit]


def build_messages(level, rula_score, contributors, language="en"):
    """Chat messages for the LLM: fixed instructions plus the case as compact JSON."""
    case = {
        "alert_level": alert_lib.LEVEL_DESCRIPTIONS[level],
        "rula_score": rula_score,
        "rula_range": "1 (acceptable) to 7 (change immediately)",
        "main_contributors": [
            {k: c[k] for k in ("label", "score", "max_score", "angles")} for c in contributors
        ],
    }
    return [
        {"role": "system",
         "content": SYSTEM_PROMPT.format(language=LANGUAGES.get(language, "English"))},
        {"role": "user", "content": json.dumps(case, separators=(",", ":"))},
    ]


def build_request(model, messages, temperature=0.2):
    """Payload for Ollama's POST /api/chat, asking for a single JSON answer."""
    return {
        "model": model,
        "messages": messages,
        "format": "json",
        "stream": False,
        "options": {"temperature": temperature},
    }


def parse_response(response_json):
    """Extracts (explanation, recommendation) from an Ollama /api/chat response.

    Returns None whenever the answer is not usable, so the caller falls back to
    the deterministic text instead of publishing something malformed.
    """
    try:
        content = response_json["message"]["content"]
        advice = json.loads(content)
        explanation = str(advice["explanation"]).strip()
        recommendation = str(advice["recommendation"]).strip()
    except (KeyError, TypeError, ValueError):
        return None
    if not explanation or not recommendation:
        return None
    return explanation, recommendation


def fallback_advice(level, rula_score, contributors, language="en"):
    """Deterministic (explanation, recommendation) built from the same inputs."""
    lang = language if language in RECOMMENDATIONS else "en"
    level_word = LEVEL_WORDS[lang].get(level, LEVEL_WORDS[lang][alert_lib.LEVEL_WARNING])

    if lang == "it":
        names = [SEGMENT_NAMES_IT[c["segment"]] for c in contributors]
        cause = ", ".join(names) if names else "postura complessiva"
        explanation = f"Rischio RULA {level_word} ({rula_score}/7), dovuto soprattutto a: {cause}."
    else:
        names = [c["label"] for c in contributors]
        cause = ", ".join(names) if names else "overall posture"
        explanation = f"RULA risk {level_word} ({rula_score}/7), mainly due to: {cause}."

    if contributors:
        recommendation = RECOMMENDATIONS[lang][contributors[0]["segment"]]
        recommendation = recommendation[0].upper() + recommendation[1:] + "."
    elif lang == "it":
        recommendation = "Rivedi la postura e la disposizione della postazione."
    else:
        recommendation = "Review the posture and the workstation layout."
    return explanation, recommendation
