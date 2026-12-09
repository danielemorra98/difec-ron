#  Distributed formation-enforcing control for UAVs robust to observation noise in relative pose measurements
## Implementation of a distributed formation-enforcing control system for UAVs, robust to observation noise.

This repository contains source code for system that allows UAVs with relative localization capabilities to converge to a desired formation, provided that the measurements are accompanied by a correct observation noise estimate.
The code accompanies a paper submitted to IEEE Transactions on Robotics (T-RO).

## Three-UAV simulation on ROS 2 Jazzy

Place the standalone `uvdar_relative_pose_simulator` package alongside this repository.
Run these commands from their parent directory after installing the Jazzy MRS packages.

```bash
export PATH=/opt/ros/jazzy/bin:/usr/bin:/bin
source /opt/ros/jazzy/setup.bash
colcon build --base-paths difec-ron uvdar_relative_pose_simulator --packages-up-to difec_ron --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
export ROS_DOMAIN_ID=82
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 launch difec_ron mrs_simulation.launch.py
```

Run one Zenoh router in a separate terminal before launching the simulator.
Source `/opt/ros/jazzy/setup.bash`, set `ROS_DOMAIN_ID=82` and
`RMW_IMPLEMENTATION=rmw_zenoh_cpp`, and leave
`ros2 run rmw_zenoh_cpp rmw_zenohd` running. Reuse an existing router if one is
already running on the default port.

The launch uses the MRS Multirotor Simulator and its built-in
HW API. It spawns three X500s on the ground, slightly offset from
the desired formation in `config/formation.csv`. DIFEC commands horizontal velocity and
heading rate for this planar scenario. MRS handles vertical stabilization. The
scenario uses a 1 m MPC collision-avoidance radius so the tracker can react to
close passes without splitting the formation at its intended spacing. Simulator
collision physics is enabled.

In the command terminal, source the same workspace and set the same discovery
environment. Run these commands from the same parent directory.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=82
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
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

Once the three vehicles are hovering, enable formation control.

```bash
for uav in uav1 uav2 uav3; do
  ros2 param set "/$uav/formation_control" control.enabled true
done
```

The observation node reads simulator odometry and publishes identified poses with
covariance on `/<uav>/uvdar/filteredPoses` at 15 Hz. The DIFEC launch supplies the
IDs from the formation CSV. The node expresses detections in each observer's
level body frame at the measurement timestamp. The orientation measurement contains heading. DIFEC sends its output
to `/<uav>/control_manager/velocity_reference`.

Close targets start with two or three visible markers depending on aspect. Targets
between 12 and 15 m start with one, and the one-marker estimate uses a nominal
range of 7.5 m and a broad depth prior. Independent marker loss can degrade the
covariance or remove a detection. [Upstream UVDAR simulator source](https://github.com/ctu-mrs/uvdar_multirobot_simulator/blob/master/src/uvdar_sim.cpp)

The ROS 2 model adds a vertical field-of-view gate and geometry-dependent bursts
of missed detections. These settings are simulation assumptions and need calibration
for a particular camera or dataset.

Use `seed:=42` to select the random seed. For a comparison with exact poses inside
the visibility envelope, set `noise_scale:=0.0 dropout_probability:=0.0
marker_dropout_probability:=0.0 use_noise:=false`. Set only `use_noise:=false`
to keep noisy observations while disabling DIFEC's covariance-aware control terms.
