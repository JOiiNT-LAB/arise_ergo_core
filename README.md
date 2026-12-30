<p align="center"> 
  <img src="images/jntlb_logo.png" alt="jntlb_logo">
</p>
<h1 align="center"> arise_ergo_core </h1>
<h3 align="center"> ROS 2 nodes for ergonomic assessment on ROS4HRI: joint angles, RULA, REBA and alerts </h3>  

</br>

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

# Description:

`arise_ergo_core` (formerly `ergo_pkg_py`) is a ROS 2 (Jazzy; v1: Humble) package that assesses the ergonomics of the people seen by a ROS4HRI pose-estimation pipeline: joint angles, RULA and REBA scores, alerts, an optional LLM explanation, and one record per sample for the DDS Enabler of the FIWARE Orion-LD context broker.

It follows [ROS4HRI (REP-155)](https://www.ros.org/reps/rep-0155.html): it reads `/humans/bodies/tracked` and the tf frames of each body (`body_<body_id>`, `<link>_<body_id>`) as published by `hri_body_detect`, and publishes its results in the body namespace, `/humans/bodies/<body_id>/`. Every node follows the tracked bodies and creates or removes its per-body publishers and subscriptions as people come and go. The message types are in the package `arise_ergo_msgs`, in this same repository ([arise_ergo_msgs/](arise_ergo_msgs)).

The logic lives in ROS-free libraries in `arise_ergo_core/arise_ergo_core/lib/`, unit-tested without ROS (`pytest arise_ergo_core/test`, from the root of this repository; not `python3 -m pytest`, which takes the sources of `arise_ergo_msgs` for the built package). The node tests need ROS and are skipped without it:

| Library | Content |
|---|---|
| `ergo_lib.py` | joint angles from the skeleton |
| `posture_lib.py` | trunk, neck and arms measured from the 2D skeleton and the depth; posture reference; validity |
| `rula_lib.py`, `reba_lib.py` | RULA and REBA scoring tables |
| `alert_lib.py` | alert level from a RULA score, edge-triggered |
| `advisor_lib.py` | what to tell the LLM and the fallback text |
| `hri_lib.py` | ROS4HRI topic and frame names, tracked-bodies bookkeeping |
| `selector_lib.py` | which body to follow |

# Nodes

| Executable | Reads | Publishes |
|---|---|---|
| `body_selector` | `/humans/bodies/tracked`, tf | `/humans/bodies/selected` (`hri_msgs/IdsList`): at most one id, the body nearest to the camera |
| `ergodata_calculator` | tf and `skeleton2d` of each body, aligned depth | `ergo_data` (`ErgoData`, 10 Hz) |
| `rula_calculator` | `ergo_data` | `rula_score` (`RULAScore`) |
| `reba_calculator` | `ergo_data` | `reba_score` (`RebaScore`) |
| `ergo_alert` | `rula_score` | `ergo_alert` (`ErgoAlert`), only when the level changes; a score with some angle not measured (`valid` false) can raise the level, not lower it |
| `ergo_advisor` (optional) | `ergo_alert`, `rula_score`, `ergo_data` | `ergo_advice` (`ErgoAdvice`), text written by a local LLM (Ollama) with a template fallback |
| `ergo_robot_reaction` (optional) | `ergo_alert` | calls `stop_service` (`std_srvs/Trigger`) on entering CRITICAL (worst level among the bodies), again until the robot confirms; the operator is told if it does not; sets `speed_scale` of `speed_node` on every change (`warning_speed_scale` unless OK); a body lost while not OK keeps the robot slow until a newly seen body reports its level, and so does a detector that sends nothing for 2 s (camera unplugged); `notice_topic` (`std_msgs/String`) on every change |
| `record_publisher` | `ergo_data`, `rula_score`, `reba_score`, `ergo_alert` | `/arise_ergo/operator/ergo_record` (`ErgoRecord`), one per `ergo_data` sample, for the DDS Enabler |

Topics without a leading `/` are `/humans/bodies/<body_id>/<name>`. Every message starts with a `std_msgs/Header` (`frame_id` = `body_<body_id>`, `stamp` = time of the skeleton sample).

Parameters:

| Node | Parameter | Default | Meaning |
|---|---|---|---|
| every node | `body_min_age` | `1.0` | seconds an id must be tracked before it is acted upon; tracker ids that live for a fraction of a second are ignored (`0` = react at first sight) |
| every per-body node | `tracked_topic` | `/humans/bodies/tracked` | where the ids come from; `/humans/bodies/selected` to follow only the person chosen by `body_selector` |
| `body_selector` | `reference_frame`, `switch_timeout`, `settle_time` | `camera_link`, `2.0`, `0.5` | frame the distance is measured from; seconds without the followed body before choosing another; seconds candidates must be there before a choice |
| `ergodata_calculator` | `posture_reference_file` | `''` | JSON file of the neutral posture reference, loaded at start and written when it is taken (service `~/recalibrate_posture`, `std_srvs/Trigger`, takes it again) |
| `ergodata_calculator` | `reference_frame` | `camera_link` | fixed frame in which the movement of `body_<body_id>` gives `speed` |
| `ergodata_calculator` | `session_id` | `''` | test session written in every sample (`ErgoData.session_id`), for the per-session metrics of arise_ergo's `validation/session_metrics.py`; can change at run time (`ros2 param set /ergodata_calculator session_id <id>`) |
| `ergodata_calculator` | `posture_from_tf` | `false` | `true` when the tf skeleton is itself the measure (test fixture): every validity flag is then true. `false` with `hri_body_detect`: only the angles measured from `skeleton2d` and the depth are valid |
| `ergo_alert` | `warning_threshold`, `critical_threshold` | `5`, `6` | RULA score for WARNING and CRITICAL. CRITICAL is 6, not RULA's 7, because wrist, shoulder raise and load are not measured; defaults in `lib/alert_lib.py`, pending review by an ergonomist |
| `record_publisher` | `record_topic` | `/arise_ergo/operator/ergo_record` | fixed topic of the `ErgoRecord` (angles, RULA, REBA, alert) of the person followed, for Orion-LD's DDS Enabler (single body) |
| `record_publisher` | `fiware_domain` | `50` | DDS domain of the `ErgoRecord`, the one Orion-LD listens on; the other topics stay on the node's own domain |
| `ergo_robot_reaction` | `stop_service`, `notice_topic`, `speed_node`, `warning_speed_scale` | `/stop_sequence`, `/operator_notice`, `/ik_trajectory_node`, `0.5` | robot stop service (ARISE v2's task executor); topic of the operator notices (shown by ARISE's `arise_operator_web`); node whose `speed_scale` parameter slows the robot (applies from its next move) and the factor used on WARNING and CRITICAL |
| `ergo_advisor` | `llm_url`, `model`, `timeout_s`, `language` | `http://127.0.0.1:11434`, `gemma4:12b`, `20.0`, `en` | local LLM and answer language (`en` or `it`) |

`ergo_data` carries validity flags (`trunk_valid`, `neck_valid`, `left_arm_valid`, `right_arm_valid`, see `posture_lib.validity`): false when the angle is the upright URDF fallback, not a measure. Metrics must leave those samples out. When a body is lost, `record_publisher` sends one last record with `in_view` and every flag false.

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

### 🛠 Dependencies

- `arise_ergo_msgs`, in this repository.
- `hri_msgs` (ROS4HRI) for `/humans/bodies/tracked`.
- A ROS4HRI body detector publishing the tf frames above, e.g. `hri_body_detect` ([ros4hri/hri_body_detect](https://github.com/ros4hri/hri_body_detect), which needs `hri_msgs` ≥ 2.3). The integration repository runs it with a RealSense camera; `hri_face_detect`, `hri_rviz` and `human_description` are used for visualisation.
- Python: `requests` (for `ergo_advisor`).

# Installation

The package is built inside the workspace of the `arise_ergo` Docker setup, which mounts this repository (both packages) and the ROS4HRI modules. To use it in another workspace:

1) #### Clone this repository (it holds `arise_ergo_core` and `arise_ergo_msgs`) inside your workspace:
    ```sh
    git clone -b arise-v2 https://github.com/JOiiNT-LAB/arise_ergo_core.git src/arise_ergo_core
    ```

2) #### Build and source:
    ```sh
    colcon build --symlink-install --packages-up-to arise_ergo_core
    source install/setup.bash
    ```

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

# Usage

The whole chain (camera, body detection, these nodes, RViz) is started by the launch files of `arise_ergo`; see its README. To run the nodes by hand, once a body detector is publishing:

```sh
ros2 run arise_ergo_core ergodata_calculator
ros2 run arise_ergo_core rula_calculator
ros2 run arise_ergo_core reba_calculator
ros2 run arise_ergo_core ergo_alert
ros2 run arise_ergo_core body_selector     # optional, one person: then add to the others
                                           # --ros-args -p tracked_topic:=/humans/bodies/selected
ros2 run arise_ergo_core record_publisher  # one person; read by Orion-LD's DDS Enabler on domain 50
ros2 run arise_ergo_core ergo_advisor      # optional, needs Ollama
```

Then `ros2 topic echo /humans/bodies/tracked` lists the ids, and `ros2 topic echo /humans/bodies/<body_id>/rula_score` shows the scores of one person. Without a camera, `arise_ergo_test.launch.py` of `arise_ergo` drives the same nodes with synthetic bodies.

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)


<!-- CONTRIBUTORS -->
<h2 id="contributors"> :scroll: Contributors</h2>
<p>
  :man: <b>Mario Corsanici</b> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Email: <a>mario.corsanici@intellimech.it</a> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; GitHub: <a href="https://github.com/mariocorsanici">@mario-corsanici</a> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Linkedin: <a href="https://www.linkedin.com/in/mario-corsanici-0b7b1a138/">@mario-corsanici-linkedin</a> <br>
</p>