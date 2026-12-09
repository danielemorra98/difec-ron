#  Distributed formation-enforcing control for UAVs robust to observation noise in relative pose measurements
## Implementation of a distributed formation-enforcing control system for UAVs, robust to observation noise.

This repository contains source code for system that allows UAVs with relative localization capabilities to converge to a desired formation, provided that the measurements are accompanied by a correct observation noise estimate.
The code accompanies a paper submitted to IEEE Transactions on Robotics (T-RO).

## Three-UAV simulation on ROS 2 Jazzy

### Build

Install the ROS 2 Jazzy MRS packages, `tmux`, and `tmuxinator`. Place
`uvdar_relative_pose_simulator` alongside `difec-ron` and run the build from
their parent directory.

```bash
export PATH=/opt/ros/jazzy/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to difec_ron --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

`difec_ron` is the ROS package name. To rebuild only the controller after its
dependencies have been built in the same workspace, use
`colcon build --packages-select difec_ron --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`.

### Start the tmux session

From the same directory, run:

```bash
./difec-ron/tmux_scripts/three_drones.sh
```

The **router** window starts or reuses the local Zenoh router on port 7447.
The **simulation** window waits for the router and runs
`ros2 launch difec_ron mrs_simulation.launch.py`. The session opens in the
**commands** window, where the workspace and ROS discovery settings are already
loaded. The default ROS domain is `82`. Set `DIFEC_WORKSPACE` before running
the script if your Colcon workspace is elsewhere.

The launch uses the MRS Multirotor Simulator and its built-in
HW API. It spawns three X500s on the ground, slightly offset from
the desired formation in `config/formation.csv`. DIFEC commands horizontal velocity and
heading rate for this planar scenario. MRS handles vertical stabilization. The
scenario uses a 1 m MPC collision-avoidance radius so the tracker can react to
close passes without splitting the formation at its intended spacing. Simulator
collision physics is enabled.

### Take off and enable DIFEC

In the **commands** window, check that the simulator is visible.

```bash
ros2 topic list --no-daemon
ros2 service list --no-daemon
```

Look for `/clock`, `/uav1/uvdar/filteredPoses`, and
`/uav1/hw_api/arming`. Wait for the MRS autostart nodes to finish their
preflight checks, then arm and switch to offboard. Autostart initiates
takeoff after the offboard transition.

```bash
for uav in uav1 uav2 uav3; do
  ros2 service call "/$uav/hw_api/arming" std_srvs/srv/SetBool '{data: true}'
done
for uav in uav1 uav2 uav3; do
  ros2 service call "/$uav/hw_api/offboard" std_srvs/srv/Trigger '{}'
done
```

Wait for `takeoff finished` from all three MRS autostart nodes in the
**simulation** window. The odometry on `/multirotor_simulator/<uav>/odom`
should show a steady altitude near 1.5 m and vertical velocity near zero.
Then enable formation control from the **commands** window.

```bash
for uav in uav1 uav2 uav3; do
  ros2 service call "/$uav/formation_control/set_parameters" rcl_interfaces/srv/SetParameters \
    '{parameters: [{name: control.enabled, value: {type: 1, bool_value: true}}]}'
done
```

### View debug markers in RViz

Run RViz in the **commands** window so it inherits the simulation's ROS settings.

```bash
ros2 run rviz2 rviz2
```

Set **Global Options → Fixed Frame** to `uav1/fcu_untilted` and use
**Add → By topic** to select displays under `/uav1/formation_control`.

| Topic suffix | Display type | What it shows |
| --- | --- | --- |
| `visualization_formation` | MarkerArray | Desired formation in UAV 1's frame |
| `visualization_u` | Marker | Computed velocity |
| `visualization_omega` | Marker | Computed heading rate |
| `visualization_p_c12` | MarkerArray | Position correction components |
| `visualization_psi_comp` | MarkerArray | Heading correction components |
| `visualization_p_c1` | MarkerArray | Intermediate geometry and covariance ellipsoids in DIFEC-RON |

For UAV 2 or UAV 3, use its topic prefix and corresponding `fcu_untilted`
frame. The detailed markers are generated when there is a subscriber and
observations arrive. They are available with `control.enabled=false`.

### Stop the session

Press Ctrl+C in the **simulation** window and wait for the launch to exit.
Then run `tmux kill-session -t difec_three_drones` from the **commands** window.

### Observation model and launch options

The observation node reads simulator odometry and publishes identified poses with
covariance on `/<uav>/uvdar/filteredPoses` at 15 Hz. The DIFEC launch supplies the
IDs from the formation CSV. The node expresses detections in each observer's
level body frame at the measurement timestamp. The orientation measurement
contains heading. DIFEC sends its output to `/<uav>/control_manager/velocity_reference`.

Close targets start with two or three visible markers depending on aspect. Targets
between 12 and 15 m start with one, and the one-marker estimate uses a nominal
range of 7.5 m and a broad depth prior. Independent marker loss can degrade the
covariance or remove a detection. [Upstream UVDAR simulator source](https://github.com/ctu-mrs/uvdar_multirobot_simulator/blob/master/src/uvdar_sim.cpp)

The ROS 2 model adds a vertical field-of-view gate and geometry-dependent bursts
of missed detections. These settings are simulation assumptions and need calibration
for a particular camera or dataset.

To pass launch options, stop the default launch with Ctrl+C in the **simulation**
window and rerun `ros2 launch difec_ron mrs_simulation.launch.py` there with
the desired arguments. Use `seed:=42` to select the random seed. For a comparison with exact poses inside
the visibility envelope, set `noise_scale:=0.0 dropout_probability:=0.0
marker_dropout_probability:=0.0 use_noise:=false`. Set only `use_noise:=false`
to keep noisy observations while disabling DIFEC's covariance-aware control terms.
