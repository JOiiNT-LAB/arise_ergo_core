<p align="center"> 
  <img src="images/jntlb_logo.png" alt="jntlb_logo">
</p>
<h1 align="center"> Arise ROS4HRI/RULA docker </h1>
<h3 align="center"> Docker container with ROS2 packages for ROS4HRI, RULA index ergonomy calculation and realsense2 interface </h3>  

</br>

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

# Description:

Ergo_pkg_py is a ROS2 package tested on Humble to compute RULA score for human ergonomy. It is based on ROS4HRI human pose estimation pipeline that can be integrated with the following packages:
    - hri_body_detect
    - hri_face_detect
    - hri_rviz
    - human_description

This package depends on hri_ergonomics_msgs for its messages (ErgoData, RULAScore, RebaScore, ErgoAlert, ErgoAdvice) and on hri_msgs (ROS4HRI) for /humans/bodies/tracked.
It is based on the libraries contained in the folder lib:
    - ergo_lib.py
    - rula_lib.py

The libraries are integrated inside the nodes, the nodes scripts are inside ergo_pkg_py folder. The ROS2 nodes are the following:

- #### ergodata_calculator_node.py: Read tf using a tf_listener coming from a posture estimation pipeline to compute the human configuration and send it to the rula calculator node

    ```msg
    float64 left_arm_angle
    float64 right_arm_angle
    float64 left_arm_abduction_angle
    float64 right_arm_abduction_angle
    float64 left_elbow_angle
    float64 right_elbow_angle
    float64 left_wrist_angle
    float64 right_wrist_angle

    float64 neck_angle
    float64 neck_frontal_angle
    float64 neck_bending_angle

    float64 trunk_angle
    float64 trunk_bending_angle
    float64 trunk_twisting_angle

    float64 left_arm_outline_angle
    float64 right_arm_outline_angle

    float64 left_arm_midline_angle
    float64 right_arm_midline_angle

    float64 left_shoulder_angle
    float64 right_shoulder_angle

    float64 left_leg_angle
    float64 right_leg_angle

    float64 left_knee_angle
    float64 right_knee_angle

    float64 external_load
    float64 speed
    ```

- #### rula_calculator_node.py: takes in input ErgoData custom message, containing the human configuration and publish RULAScore custom message with all the RULA score

    ```msg
    int32 full

    int32 neck
    int32 trunk
    int32 neck_trunk_leg

    int32 left_upper_arm
    int32 right_upper_arm
    int32 upper_arm

    int32 left_lower_arm
    int32 right_lower_arm
    int32 lower_arm

    int32 left_wrist
    int32 right_wrist

    int32 wrist
    int32 wrist_arm
    int32 wrist_twist

    int32 leg
    ```

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

### 🛠 Dependencies

This package requires:

- [`hri_ergonomics_msgs`](https://github.com/JOiiNT-LAB/arise_ergo_dckr/tree/feature/ros4hri-ergo-advisor/components/hri_ergonomics_msgs), which lives in the `arise_ergo_dckr` integration repository and provides `ErgoData`, `RULAScore`, `RebaScore`, `ErgoAlert` and `ErgoAdvice`;
- `hri_msgs` (ROS4HRI), installed with `ros-humble-hri-msgs`.

# Installation

1) #### Get hri_ergonomics_msgs inside your workspace (from the arise_ergo_dckr repository):
    ```sh
    git clone -b feature/ros4hri-ergo-advisor https://github.com/JOiiNT-LAB/arise_ergo_dckr.git /tmp/arise_ergo_dckr
    cp -r /tmp/arise_ergo_dckr/components/hri_ergonomics_msgs src/
    ```

2) #### Clone ergo_pkg_py repo inside your workspace:
    ```sh
    git clone https://github.com/JOiiNT-LAB/ergo_pkg_py.git
    ```

3) #### Compile super_dckr docker image
    ```sh
    cd path/to/your/ros/workspace
    catkin_make
    source path/to/your/ros/workspace/install/setup.bash
    ```

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)

# Usage

1) #### launch the ergonomy calculator node: 
    ```sh
    ros2 run ergo_pkg_py ergodata_calculator_node
    ```

2) #### launch the ergonomy calculator node:
    ```sh
    ros2 run ergo_pkg_py rula_calculator
    ```

![-----------------------------------------------------](https://raw.githubusercontent.com/andreasbm/readme/master/assets/lines/rainbow.png)


<!-- CONTRIBUTORS -->
<h2 id="contributors"> :scroll: Contributors</h2>
<p>
  :man: <b>Mario Corsanici</b> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Email: <a>mario.corsanici@intellimech.it</a> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; GitHub: <a href="https://github.com/mariocorsanici">@mario-corsanici</a> <br>
  &nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Linkedin: <a href="https://www.linkedin.com/in/mario-corsanici-0b7b1a138/">@mario-corsanici-linkedin</a> <br>
</p>