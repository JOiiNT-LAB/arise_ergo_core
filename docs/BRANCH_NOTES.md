# Branch notes — `feature/ros4hri-ergo-advisor`

> **v1 history.** These notes describe v1 (tag `v1.0.0`), with the names of that time:
> `ergo_pkg_py` is now `arise_ergo_core`, `hri_ergonomics_msgs` is `arise_ergo_msgs`, the FIWARE
> stack moved to `arise_fiware`. v2 changes and their checks: `docs/validation-v2.md` of `arise_ergo`.

Status: 2026-10-09. What changed in this package on the branch, why, how it was
checked and the known limitations. The README describes the package as it is now. The
integration repository (`arise_ergo_dckr`) has the notes for the whole pipeline:
`docs/BRANCH_NOTES.md` there.

## Changes

| Change | Commit |
|---|---|
| `orion_bridge` mirrors the RULA/REBA partial scores and the alert state to Orion-LD next to the angles | `0f9e7a4` |
| `lib/orion_lib.py`: attribute naming and the per-body latest-score cache, with tests | `0f9e7a4` |
| `TrackedBodies` / `BodyTracker`: a new id is acted upon only after `body_min_age` seconds | `b91d298` |
| README rewritten for the six nodes, their parameters and the libraries | `dfa93ea`, `26060f0` |
| `body_selector` + `lib/selector_lib.py`: one body to follow on `/humans/bodies/selected`; `tracked_topic` parameter of every node; `entity_name` parameter of `orion_bridge` | not committed yet |
| `lib/posture_lib.py`: trunk, neck and arms measured from `skeleton2d` and the aligned depth, smoothing, neutral posture reference file | not committed yet |
| `ergodata_calculator`: uses the measured posture (URDF/tf as fallback), `posture_reference_file` parameter, `~/recalibrate_posture` service | not committed yet |
| `rula_lib`: neck rounding tolerance, side bending read on both sides, arm abduction scored, muscle use (`StaticPosture`, used by `rula_calculator`); `reba_lib`: neck rounding tolerance | not committed yet |

Earlier on the branch: per-body topics under `/humans/bodies/<body_id>/`,
`ergo_alert`, `ergo_advisor`, the `std_msgs/Header` on every message, messages moved
to `hri_ergonomics_msgs`.

## Design notes

**Orion entity.** One entity per body id, `urn:ngsi-ld:ErgoData:<body_id>`, flat
attributes: the 26 `ergo_data` fields, `rula_<field>` and `reba_<field>` for every
field of the score messages (`rula_full`, `rula_trunk`, `rula_left_upper_arm`,
`reba_full`, …), `alert_level` (0 OK, 1 warning, 2 critical) and
`alert_description`. QuantumLeap turns each attribute into a CrateDB column of
`etergodata`, adding columns on its own.

**One update per sample.** The scores arrive on their own topics, but every Orion
update is a notification and a CrateDB row. `orion_bridge` keeps the latest values in
`LatestScores` and merges them into each `ergo_data` sample. A score is therefore at
most one calculation cycle older than the angles beside it; this shows in the rows
around a posture change (for example RULA 5 with a trunk angle of 25°).

**`POST /attrs`, not `PATCH`.** `PATCH` refuses attributes the entity does not have
yet: an entity created by the previous bridge, or the first sample before any score
arrived. Appending avoids both.

**`body_min_age`.** A tracker can emit ids that live for a fraction of a second.
`TrackedBodies(removal_timeout, min_age)` keeps a new id pending until it has been
present for `min_age` seconds; a pending id that disappears is never reported and a
short gap while pending is tolerated. `min_age=0` is the old behaviour. Removal of
confirmed bodies is unchanged (grace period `removal_timeout`, 2 s).

**Posture from `skeleton2d` and depth.** `hri_body_detect` publishes the URDF `waist`
and head joints always at 0 and fits the arms by inverse kinematics on the wrist
only, so trunk, neck and arms read from tf are not the person's. `posture_lib` works
on the 2D keypoints (`skeleton2d`) and the depth aligned to the colour image
(`depth_image`, `depth_info`, remapped by the launch):

- `skeleton_points`: pelvis and sternum at the 2D midpoints of hips and shoulders,
  back-projected with the median depth; hips and shoulders get the depth of their
  midpoint (their own lies on the silhouette edge); elbows and wrists take the
  nearest surface (20 % quantile of the window), bounded by the arm lengths (0.6 and
  0.5 of the trunk length, ×1.3), and a hand covering its elbow gives the elbow the
  depth that fits both lengths;
- `compute_posture`: trunk flexion and side bending from the pelvis-sternum segment;
  neck from the 2D face (head pitch from the nose below the ears line, corrected for
  the line of sight; roll of the ears line against the shoulders), relative to the
  trunk; impossible values dropped;
- `compute_arm_angles`: the ten `ErgoData` arm fields, same conventions as the tf
  computation, relative to the measured trunk;
- `PostureSmoother` (One Euro filter, last value kept 2 s), `NeutralPosture` (2 s
  still within 5° std), `relative_posture` (removes the reference, drops a neck
  outside −70…90°), `load_reference` / `save_reference` (JSON).

`ergodata_calculator` overrides the trunk, neck and arm fields with these values when
they are less than 2 s old and falls back to the tf values otherwise. The reference
(`posture_reference_file`, empty = none) is loaded at start; if missing, the first
body standing still sets it and it is saved. Without a `p_head` frame (the test
fixture) the neck fallback is computed from the head and torso links as before.

**RULA abduction and muscle use.** With wrist, shoulder raise, load and muscle use
neutral and abduction disabled, the arm score A never exceeded 4 and RULA never
exceeded 6. `compute_step1_arm_abducted` now gives +1 for an arm raised at least 20°
and pointing more to the side than forward (abduction angle ≥ 135°); the old rule
read the left arm with the opposite convention. `compute_score(ergo_msg, muscle_use)`
adds muscle use to A and B; `rula_calculator` sets it from `StaticPosture` (trunk,
neck, arms and elbows within 15° for more than 60 s).

## Checked

- Unit tests: `python3 -m pytest test` → 161 passed in the container (new:
  `test_posture_lib.py` on synthetic depth images, abduction, muscle use, the neck
  tolerance).
- Live with the D435: trunk 0–8° upright and 47–75° bent, RULA up to 7; posture
  reference measured and reloaded from the file. Arm angles only with free
  movements, not posture by posture.
- Test launch (fixture): the six postures give the scores of the integration README.
- Live, with the synthetic fixture and the full FIWARE stack: scores and alert state
  arrive in Orion, and in CrateDB as columns (RULA 2–5, REBA up to 5, alert level 1).
- Live, upstream `hri_body_detect` on a clip of two people: bodies created in 40 s
  went from 21 to 10 with `body_min_age` 1.0.

## Known limitations

- The posture measure assumes a person roughly facing the camera with hips, shoulders
  and face in view; trunk twist, shoulder raise and wrists are still not measured.
- A missing measure is not flagged: trunk and neck fall back to the upright URDF.
- Repeated actions (the other RULA muscle-use case) are not detected; REBA activity is
  still neutral.
- Ids are tracker ids, not persons: a person who leaves the view and returns gets a
  new id and a new entity.
- `ergo_advisor` was run with the template fallback only, not with a real model.
- The advisor texts (`ergo_advice`) are not mirrored to Orion.
