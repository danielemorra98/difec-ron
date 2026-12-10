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

Run the saved layout from the **commands** window while the simulation is running.

```bash
ros2 launch difec_ron formation_view.launch.py
```

The colored arrows are the live simulator poses of UAV 1 (blue), UAV 2 (green),
and UAV 3 (pink). The yellow triangle is the desired formation relative to
UAV 1. The launcher connects UAV 1's TF tree to the simulator's ground-truth
frame so RViz can show both together. This optional launch is for the MRS
simulation.

Expand **Displays** to turn on UAV 1's velocity, correction terms, or covariance
ellipsoids. The detailed markers are generated when there is a subscriber and
observations arrive. They are available with `control.enabled=false`.
Press Ctrl+C in the **commands** window to close the RViz launch.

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

## Record and compare a two-phase experiment

The experiment runner accepts `--noise-model uvdar` (default) or
`--noise-model paper_gaussian`. The latter samples independent Gaussian
errors with radial standard deviation equal to 10% of range, transverse
standard deviation equal to 0.03 times range, and relative yaw standard
deviation of 0.26 rad. The transverse setting uses the small-angle bearing
approximation in both transverse directions to give the 3D controller a
full position covariance. It skips range and field of view gates, marker
loss, and link outages. Odometry synchronization still applies.

Edit `config/paper_gaussian.yaml` in the `uvdar_relative_pose_simulator` package to change the three Gaussian
sigmas. The range setting is a fraction of true range, and both angle settings
are in radians. All three are multiplied by `noise_scale` at startup.

To compare the controllers from fresh starts, run the following from the
sourced workspace after rebuilding both packages:

```bash
for model in uvdar paper_gaussian; do
  for mode in difec difec-ron; do
    /usr/bin/python3 difec-ron/scripts/run_formation_experiment.py \
      --noise-model "$model" --mode "$mode" --seed 42 --seconds 25 \
      --output "bags/compare_${model}/42_${mode}" || break 2
  done
  /usr/bin/python3 difec-ron/scripts/plot_formation_experiment.py \
    "bags/compare_${model}" --compare || break
done
```

For manual launches, pass `noise_model:=paper_gaussian` to
`mrs_simulation.launch.py`, or set `DIFEC_NOISE_MODEL=paper_gaussian`
when invoking `three_drones.sh`.

Build both packages first. From the workspace root, source Jazzy and the
workspace, then run the experiment script in a regular terminal.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
/usr/bin/python3 difec-ron/scripts/run_formation_experiment.py --output bags/difec-comparison-01
```

The runner opens a new detached tmux session on ROS domain 83. Use `--domain`
to select a different unused domain. It records an MCAP bag, arms the simulated
drones, switches to offboard, and waits for a stable hover. It then enables
plain DIFEC for 10 simulation seconds and switches all three controllers to
DIFEC-RON for another 10 simulation seconds. The observation generator stays
noisy throughout. The runner saves the phase timestamps and configuration
beside the bag and closes the tmux session when it finishes.

Create the plots from the same Jazzy environment with Python, NumPy, and
Matplotlib installed.

```bash
/usr/bin/python3 difec-ron/scripts/plot_formation_experiment.py bags/difec-comparison-01
```

The `plots/` directory contains the full-run timeline, a comparison aligned
to each phase start, and a CSV with the per-phase metrics. The metrics use
simulator ground truth at synchronized timestamps and report horizontal
edge-length error and relative heading error.

This is a sequential comparison. DIFEC-RON starts from the formation reached
by plain DIFEC. Use independently restarted runs to compare convergence from
the same initial formation.

For a fresh-start comparison, use a separate run per controller and repeat
the pair with several sensor seeds. Put all run directories under one batch
directory. For example, from a terminal with Jazzy and the workspace sourced:

```bash
for seed in 42 43 44; do
  for mode in difec difec-ron; do
    /usr/bin/python3 difec-ron/scripts/run_formation_experiment.py \
      --mode "$mode" --seed "$seed" --seconds 25 \
      --output "bags/fresh-comparison/${seed}_${mode}"
  done
done
/usr/bin/python3 difec-ron/scripts/plot_formation_experiment.py \
  --compare bags/fresh-comparison --final-window 5
```

The comparison plots show the full convergence histories and pair the final
five-second RMSE values by seed. The two controllers start from the same
configured spawn poses, with the same sensor settings. Their closed-loop
trajectories can expose the sensor to different geometries.
