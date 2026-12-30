# arise_ergo_msgs

Ergonomic assessment interfaces for the ARISE Ergo pipeline, designed as an
extension of [ROS4HRI (REP-155)](https://www.ros.org/reps/rep-0155.html).
ROS4HRI's `hri_msgs` defines no ergonomic types, so these messages fill that gap
while following its conventions: each one starts with a `std_msgs/Header`
(`frame_id` = `body_<body_id>`, `stamp` = time of the skeleton sample) and is
published in the body namespace.

| Message | Topic | Content |
|---|---|---|
| `ErgoData` | `/humans/bodies/<body_id>/ergo_data` | joint angles (degrees), speed, validity flags (`trunk_valid`, …, `in_view`: false = not measured) and `session_id` |
| `RULAScore` | `/humans/bodies/<body_id>/rula_score` | RULA final score (1–7), partial scores and `valid` (every angle it needs was measured) |
| `RebaScore` | `/humans/bodies/<body_id>/reba_score` | REBA final score (1–15) and partial scores |
| `ErgoAlert` | `/humans/bodies/<body_id>/ergo_alert` | OK / WARNING / CRITICAL, sent on level change |
| `ErgoAdvice` | `/humans/bodies/<body_id>/ergo_advice` | explanation + recommendation for an alert |
| `ErgoRecord` | `/arise_ergo/operator/ergo_record` | angles, RULA, REBA and alert of the person followed, for the DDS Enabler |

## Build

```bash
git clone -b arise-v2 https://github.com/JOiiNT-LAB/arise_ergo_core.git src/arise_ergo_core
colcon build --packages-select arise_ergo_msgs
```

Depends only on `std_msgs`. It lives in the `arise_ergo_core` repository, next to the package that
publishes it.

## History

Until v1.0.0 the package was `hri_ergonomics_msgs`, inside the `arise_ergo_dckr` repository
(`components/hri_ergonomics_msgs`); before that the definitions were part of `jntlb_fwk_msgs`.
Version 2.0.0 renames the package only: the message definitions are unchanged, so a v1 bag reads
with the new types once the type name is mapped (`hri_ergonomics_msgs/msg/X` →
`arise_ergo_msgs/msg/X`). Version 2.1.0 adds `ErgoRecord`, the validity flags and `session_id`: a bag recorded
before it no longer matches `ErgoData` and `RULAScore`.
