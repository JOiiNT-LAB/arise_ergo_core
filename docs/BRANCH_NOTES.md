# Branch notes — `feature/ros4hri-ergo-advisor`

Status: 2026-10-09. What changed in this package on the branch, why, how it was
checked, what is open. The README describes the package as it is now. The
integration repository (`arise_ergo_dckr`) has the notes for the whole pipeline:
`docs/BRANCH_NOTES.md` there.

## Changes

| Change | Commit |
|---|---|
| `orion_bridge` mirrors the RULA/REBA partial scores and the alert state to Orion-LD next to the angles | `0f9e7a4` |
| `lib/orion_lib.py`: attribute naming and the per-body latest-score cache, with tests | `0f9e7a4` |
| `TrackedBodies` / `BodyTracker`: a new id is acted upon only after `body_min_age` seconds | `b91d298` |
| README rewritten for the six nodes, their parameters and the libraries | `dfa93ea`, `26060f0` |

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

## Checked

- Unit tests: `python3 -m pytest test` → 99 passed, 2 skipped (new: 6 for
  `orion_lib`, 5 for the pending-id logic).
- Live, with the synthetic fixture and the full FIWARE stack: scores and alert state
  arrive in Orion, and in CrateDB as columns (RULA 2–5, REBA up to 5, alert level 1).
- Live, upstream `hri_body_detect` on a clip of two people: bodies created in 40 s
  went from 21 to 10 with `body_min_age` 1.0.

## Open items

- `neck_angle` can come out as a rounding residue such as −4.3e-14 on real tracker
  data; `rula_lib`/`reba_lib` treat any negative neck angle as extension. A small
  rounding step in `ergo_lib` would remove it.
- Ids are tracker ids, not persons: a person who leaves the view and returns gets a
  new id and a new entity. The entity model is under discussion in the integration
  repository notes.
- `ergo_advisor` was run with the template fallback only, not with a real model.
- The advisor texts (`ergo_advice`) are not mirrored to Orion.
