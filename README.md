# AIRB Workspace — Milestone 3

**AI for Robotics (MCTR912) · TurtleBot3 Waffle Pi + OpenMANIPULATOR-X · ROS 2 Jazzy · Gazebo Harmonic**

This workspace is the robot you will use for Milestone 3. It contains a working Milestone 1 system:

- the robot spawned in the course house,
- localization on the course map with Nav2,
- keyboard teleoperation,
- nodes that navigate to rooms and operate the gripper.

Like a real robot, its sensors are **noisy**. In Milestone 3 you will:

1. **Part A:** measure how bad the raw sensor data is, then implement a **Kalman filter** that gives the robot an accurate belief about its own motion.
2. **Part B:** connect your **Milestone 2 symbolic planner**, so that goals typed in the CLI are planned and then executed by the robot in Gazebo.

---

## 1. Workspace contents

```
airb_ws/
├── README.md
└── src/
    ├── airb_simulation/                  the robot and its world (do not modify)
    │   ├── launch/                       bringup, simulation, navigation, slam
    │   ├── config/                       Nav2, controllers, Gazebo bridge
    │   ├── worlds/ models/ maps/         course house and its map
    │   └── airb_simulation/              robot model, wheel odometry, evaluation tool
    ├── airb_control/                     robot-control nodes (you may extend these)
    │   ├── airb_control/                 teleop.py, navigation.py, manipulator.py
    │   └── config/locations.yaml         named goals (room coordinates)
    └── turtlebot3_manipulation_description/   ROBOTIS robot description (jazzy branch, unmodified)
```

Create your own packages next to these, for example `src/<team>_localization` and `src/<team>_planner`.

## 2. Setup

Requirements: Ubuntu 24.04 with **ROS 2 Jazzy Desktop** ([installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)).

```bash
# 1. Get the workspace (or unzip it to ~/airb_ws)
git clone https://github.com/a7medm0stafa/AIRB_project.git ~/airb_ws
cd ~/airb_ws

# 2. Install the dependencies (Gazebo Harmonic, ros_gz, ros2_control, Nav2, ...)
sudo apt update
sudo apt install python3-rosdep python3-colcon-common-extensions
sudo rosdep init        # only once per computer; ignore "already initialized"
rosdep update
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y

# 3. Build
colcon build --symlink-install
source install/setup.bash
```

Add `source ~/airb_ws/install/setup.bash` to your `~/.bashrc`, or run it in every new terminal.

## 3. Using the robot

### Start the simulation

```bash
ros2 launch airb_simulation bringup.launch.py
```

This starts Gazebo, the robot and its controllers, Nav2 and RViz. Wait until the terminal prints
`Managed nodes are active` twice (localization and navigation). The robot starts in the living room
at (-2.65, 1.0), and AMCL is already initialized there.

| Launch argument | Default | Meaning |
|---|---|---|
| `gui` / `rviz` | `true` | show the Gazebo window / RViz |
| `publish_odom_tf` | `true` | the wheel odometry publishes `odom → base_footprint`; set `false` when your filter does (Part A) |
| `evaluate` | `false` | compare `/odom` and `/odometry/filtered` with ground truth (Part A) |
| `results_dir` | — | folder for the evaluation CSV files |

The map frame is the Gazebo world frame: a point (x, y) read in Gazebo is the same (x, y) on the map.

### Teleoperation

```bash
ros2 run airb_control teleop      # keep this terminal focused
```

```
Base:     w / x  faster / slower forward     a / d  turn left / right     s or space  stop
Arm:      u / j  joint1 ±    i / k  joint2 ±    o / l  joint3 ±    p / ;  joint4 ±    h  home pose
Gripper:  g  open    c  close                                                  Ctrl-C  quit
```

### Navigation

```bash
ros2 run airb_control go_to diningroom       # a name from config/locations.yaml
ros2 run airb_control go_to 1.0 2.0          # x y in metres (map frame)
ros2 run airb_control go_to 1.0 2.0 90       # x y yaw (degrees)
```

For use from another node, run the navigator:

```bash
ros2 run airb_control navigator
ros2 topic pub --once /navigator/goal_location std_msgs/msg/String "{data: bedroom}"
ros2 topic echo /navigator/status            # ACTIVE bedroom ... SUCCEEDED bedroom
```

`config/locations.yaml` contains example rooms. Replace them with the rooms of your Milestone 2 model.

### Manipulator

```bash
ros2 run airb_control manipulator
ros2 service call /manipulator/pick  std_srvs/srv/Trigger     # open, reach, close, home
ros2 service call /manipulator/place std_srvs/srv/Trigger     # reach, open, home
```

`/manipulator/open`, `/close`, `/reach` and `/home` are also available. The arm poses are parameters of the node.

### Optional: build your own map with SLAM

```bash
ros2 launch airb_simulation slam.launch.py
ros2 run airb_control teleop
ros2 run nav2_map_server map_saver_cli -f ~/my_house_map
```

### Interfaces

| Name | Type | Description |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | base velocity command (≤ 0.26 m/s, ≤ 1.82 rad/s) |
| `/odom` | `nav_msgs/Odometry` | wheel odometry, 50 Hz — **noisy** |
| `/imu` | `sensor_msgs/Imu` | gyroscope + accelerometer, 100 Hz — **noisy** |
| `/scan` | `sensor_msgs/LaserScan` | 360° LiDAR, 5 Hz — **noisy** |
| `/amcl_pose` | `geometry_msgs/PoseWithCovarianceStamped` | AMCL pose estimate in `map` |
| `/joint_states` | `sensor_msgs/JointState` | arm and gripper joints |
| `/navigate_to_pose` | `nav2_msgs/action/NavigateToPose` | Nav2 action |
| `/navigator/goal_location` | `std_msgs/String` | go to a named location |
| `/navigator/goal_pose` | `geometry_msgs/PoseStamped` | go to a pose (`frame_id: map`) |
| `/navigator/cancel` | `std_msgs/Empty` | cancel the current goal |
| `/navigator/status` | `std_msgs/String` | `ACTIVE <goal>`, `SUCCEEDED <goal>`, `FAILED <goal>: <reason>`, `CANCELED <goal>` |
| `/manipulator/{open,close,reach,home,pick,place}` | `std_srvs/srv/Trigger` | blocking; `success` reports the outcome |
| `/ground_truth/odom` | `nav_msgs/Odometry` | true pose from the simulator — **evaluation only** |

TF tree: `map → odom` (AMCL) `→ base_footprint` (wheel odometry, or your filter) `→ base_link → sensors / arm`.

---

## 4. Milestone 3 — Part A: State estimation with a Kalman filter

### A.1 Problem statement

Real sensors are never perfect, and neither are this robot's:

* **Wheel odometry (`/odom`)** is computed from the wheel encoders. The wheel dimensions are not exactly known,
  the readings are noisy, and the wheels sometimes slip. The pose in `/odom` is the integral of these measured
  velocities, so its error **grows without bound** (drift).
* **IMU (`/imu`)** measures angular velocity (gyroscope) and linear acceleration (accelerometer). Both have
  white noise and a constant bias that is different every run. The IMU does **not** provide an orientation:
  `orientation` is all zeros.
* **LiDAR (`/scan`)** ranges have Gaussian noise.

The noise is part of the robot and cannot be changed. Your filter is evaluated against this robot.

Your task is to estimate the robot's motion (its pose in the `odom` frame) more accurately than raw odometry
by fusing the sensors with a Kalman filter.

### A.2 Baseline: the unfiltered robot

Before writing the filter, measure the problem. Start the simulation with the evaluator, then drive the
**evaluation route**: a loop of about 14 m from the living room through the bedroom and the study room
and back to the start (two doorways and plenty of turning):

```bash
ros2 launch airb_simulation bringup.launch.py evaluate:=true results_dir:=~/ms3_results/raw
# in a second terminal, once Nav2 is active:
for room in bedroom studyroom livingroom; do ros2 run airb_control go_to $room; done
```

Since the route ends where it started, the final `/odom` pose shows the accumulated drift directly
(it should be (0, 0)). Start a new simulation for every run, so that each run starts from the same pose.

Every 5 s the evaluator logs the current error, RMSE and maximum error of `/odom` (and of `/odometry/filtered`
once it exists). It writes one CSV file per estimate to `results_dir`:

```
time, true_x, true_y, true_yaw, est_x, est_y, est_yaw, position_error, yaw_error
```

Poses are in the odom frame, relative to the starting pose. `map_tf.csv` evaluates the full
`map → base_footprint` chain in the map frame. Record a rosbag of `/odom` and `/imu` as well
(`ros2 bag record /odom /imu /ground_truth/odom`).

**Report (baseline):**
- the true path vs. the `/odom` path (x–y plot),
- position and heading error over time,
- RMSE and maximum error,
- a plot of the raw gyroscope signal (`/imu` angular_velocity.z) against the true angular velocity
  (`/ground_truth/odom` twist.angular.z),
- a short discussion of which error sources you can see.

### A.3 Filter design

The Kalman filter estimates a state $\mathbf{s}$ from a **transition model** (how the state evolves) and
**observation models** (what each sensor measures), each with its own noise.

**State.** A suggested state for a differential-drive robot is

$$\mathbf{s} = [\,x,\; y,\; \theta,\; v,\; \omega\,]^T$$

where $(x, y, \theta)$ is the pose in the `odom` frame, $v$ is the forward velocity and $\omega$ is the yaw rate.
You may extend it, for example with a gyroscope bias $b_g$.

**Transition model.** The TurtleBot3 is a differential-drive (unicycle) robot. Over a time step $\Delta t$:

$$
\begin{aligned}
x_k &= x_{k-1} + v_{k-1}\,\Delta t\,\cos\theta_{k-1} \\
y_k &= y_{k-1} + v_{k-1}\,\Delta t\,\sin\theta_{k-1} \\
\theta_k &= \theta_{k-1} + \omega_{k-1}\,\Delta t \\
v_k &= v_{k-1} \\
\omega_k &= \omega_{k-1}
\end{aligned}
\qquad\Longrightarrow\qquad
\mathbf{s}_k = f(\mathbf{s}_{k-1}) + \mathbf{w}_k,\quad \mathbf{w}_k \sim \mathcal{N}(0, \mathbf{Q})
$$

The velocities are modelled as (nearly) constant. Their changes are absorbed by the **process noise**
$\mathbf{Q}$. Alternatively, use the command on `/cmd_vel` as the control input $\mathbf{u}_k = (v, \omega)$.
Because $f$ is nonlinear in $\theta$, use an **Extended Kalman Filter** with the Jacobian

$$
\mathbf{F}_k = \frac{\partial f}{\partial \mathbf{s}} =
\begin{bmatrix}
1 & 0 & -v\Delta t\sin\theta & \Delta t\cos\theta & 0 \\
0 & 1 & \;\;\, v\Delta t\cos\theta & \Delta t\sin\theta & 0 \\
0 & 0 & 1 & 0 & \Delta t \\
0 & 0 & 0 & 1 & 0 \\
0 & 0 & 0 & 0 & 1
\end{bmatrix}
$$

**Observation models.** Each sensor gives a measurement $\mathbf{z} = h(\mathbf{s}) + \mathbf{n}$ with
**sensor noise** $\mathbf{n} \sim \mathcal{N}(0, \mathbf{R})$:

| Sensor | Measurement $\mathbf{z}$ | $h(\mathbf{s})$ | $\mathbf{H}$ | $\mathbf{R}$ (nominal) |
|---|---|---|---|---|
| Wheel odometry `/odom` | `twist.linear.x`, `twist.angular.z` | $[\,v,\ \omega\,]^T$ | $\begin{bmatrix}0&0&0&1&0\\0&0&0&0&1\end{bmatrix}$ | `twist.covariance[0]`, `[35]` |
| Gyroscope `/imu` | `angular_velocity.z` | $\omega$ (+ $b_g$ if modelled) | $[\,0\ 0\ 0\ 0\ 1\,]$ | `angular_velocity_covariance[8]` |
| Accelerometer `/imu` (optional) | `linear_acceleration.x` | $\dot v$ (needs $\dot v$ or $a$ in the state) | — | `linear_acceleration_covariance[0]` |

Use the velocities from `/odom` (the twist), not its pose. The pose is the drifting integral that you are
trying to improve.

**The filter loop.**

$$
\textbf{Predict:}\quad \bar{\mathbf{s}}_k = f(\mathbf{s}_{k-1}),\qquad
\bar{\mathbf{P}}_k = \mathbf{F}_k \mathbf{P}_{k-1} \mathbf{F}_k^T + \mathbf{Q}
$$

$$
\textbf{Update:}\quad \mathbf{y} = \mathbf{z} - h(\bar{\mathbf{s}}_k),\quad
\mathbf{S} = \mathbf{H}\bar{\mathbf{P}}_k\mathbf{H}^T + \mathbf{R},\quad
\mathbf{K} = \bar{\mathbf{P}}_k\mathbf{H}^T\mathbf{S}^{-1},\quad
\mathbf{s}_k = \bar{\mathbf{s}}_k + \mathbf{K}\mathbf{y},\quad
\mathbf{P}_k = (\mathbf{I} - \mathbf{K}\mathbf{H})\bar{\mathbf{P}}_k
$$

Run the prediction up to each measurement's timestamp, then apply that sensor's update. The sensors arrive
at different rates.

**Noise.**
* **Process noise $\mathbf{Q}$** expresses how much the true state can change in a step that the model does
  not predict, for example the robot accelerating or turning. You choose and tune it.
* **Sensor noise $\mathbf{R}$**: the covariance fields of the messages contain the nominal (datasheet) noise.
  They do not describe systematic errors such as scale errors, slip or bias, so you will need to tune
  $\mathbf{R}$ and $\mathbf{Q}$ and justify your choice.

**Hints.**
- Wrap angles to $(-\pi, \pi]$ after the prediction and in the innovation $\mathbf{y}$.
- When the wheels are not turning, the encoders read exactly zero. That is a very reliable measurement.
- The gyroscope bias is constant during a run. A biased gyroscope that is trusted blindly makes the heading
  drift. Think about how to detect or estimate the bias (for example while the robot stands still).
- Wheel odometry and IMU both measure **velocities**, so nothing in this filter observes the absolute position.
  Some drift will remain. As an extension, you can fuse `/amcl_pose` (absolute position from the LiDAR and the map)
  in a filter that runs in the `map` frame.

### A.4 Implementation requirements

1. Implement the filter yourself (numpy is fine). Do not use `robot_localization` or another ready-made filter.
2. Create a ROS 2 node in your own package that:
   - subscribes to `/odom` and `/imu` (and optionally `/cmd_vel`),
   - publishes `nav_msgs/Odometry` on **`/odometry/filtered`** (`frame_id: odom`, `child_frame_id: base_footprint`,
     with pose and twist covariance from $\mathbf{P}$),
   - broadcasts the TF **`odom → base_footprint`** from the filtered estimate.
3. Run the robot with your filter in charge of the TF:

   ```bash
   ros2 launch airb_simulation bringup.launch.py publish_odom_tf:=false evaluate:=true results_dir:=~/ms3_results/filtered
   ros2 run <team>_localization <your_filter_node>
   ```

   Teleoperation and Nav2 navigation must work normally with your filter running. AMCL keeps publishing
   `map → odom` on top of your estimate.
4. `/ground_truth/odom` and the `/sim/...` Gazebo topics are **for evaluation only**. Your filter must not
   subscribe to them. Do not modify the `airb_simulation` package. The evaluation uses the original package.

### A.5 Results

Drive the same evaluation route with your filter, and report:
- the true path, the raw `/odom` path and the filtered path in one x–y plot,
- position and heading error over time for raw vs. filtered,
- a table of RMSE and maximum error (raw vs. filtered); repeat the route at least 3 times, since the noise is random,
- your $\mathbf{Q}$ and $\mathbf{R}$, and how you chose them,
- the effect of each sensor (for example wheel odometry only vs. wheel odometry + IMU),
- a discussion of the remaining error.

---

## 5. Milestone 3 — Part B: Symbolic planning on the robot

Integrate your Milestone 2 planner with the robot, running **with your filter** from Part A.

The system has four components:

1. **CLI & KB manager**: the Python program from Milestone 2. It maintains the Knowledge Base, reads goals from
   the terminal, generates the PDDL problem and calls the planner.
2. **PDDL planner**: produces the sequence of symbolic actions.
3. **Plan execution node (new)**: a ROS 2 node that executes each action in Gazebo:
   - `move ?from ?to` → navigate to the room (`/navigator/goal_location`, `/navigator/goal_pose`, or Nav2 directly),
     and wait for `SUCCEEDED` / `FAILED`,
   - `pick ?obj ?room` → `/manipulator/pick`,
   - `place ?obj ?room` → `/manipulator/place`,
   - after each action, report the outcome so that the KB is updated. Stop the plan if an action fails.
4. **Gazebo simulation**: this workspace.

The robot must be able to:
- receive a goal from the CLI,
- generate a plan with the PDDL planner,
- execute every action in Gazebo through ROS 2,
- navigate between rooms with Nav2,
- perform the manipulation actions with the OpenMANIPULATOR,
- update the KB after each executed action.

Use the room coordinates from your Milestone 2 world model. The map frame equals the Gazebo frame, so the
coordinates can be read directly in Gazebo. Check that each room position is in free space on the map.

## 6. Deliverables and evaluation

Submit one `.zip` file containing:

1. **Report**
   - all content from Milestone 2,
   - ROS 2 architecture: nodes, topics, services, actions and launch files (including your filter node),
   - world model: room coordinates, initial objects, connectivity,
   - Part A: problem statement, baseline results (A.2), filter design with your models and noise matrices
     (A.3), results and discussion (A.5),
   - Part B: description of the planner, the plan execution node and the KB updates,
   - evaluation of the overall system performance and screenshots from the simulation.
2. **ROS 2 packages**: your filter and planner packages with all nodes, launch files and Python code, plus any
   changes to `airb_control`.
3. **Demonstration video** showing:
   - the raw vs. filtered estimate while the robot drives (for example in RViz, or with live plots),
   - running your CLI and entering different goals,
   - the planner output,
   - the TurtleBot moving in the Gazebo house and the manipulator performing actions,
   - the KB updates after each step.

**Evaluated on:** correctness of the filter and its improvement over raw odometry, quality of the analysis,
correct integration of symbolic planning with ROS 2 execution, successful navigation between rooms,
correct manipulator actions, and accurate and consistent KB updates.

**Deadline:** see the course page.

---

## 7. Notes

- **Map:** the course map with its origin aligned to the Gazebo world, so map and Gazebo coordinates are identical.
- **Robot model:** `turtlebot3_manipulation_description` comes from the `jazzy` branch of
  [ROBOTIS-GIT/turtlebot3_manipulation](https://github.com/ROBOTIS-GIT/turtlebot3_manipulation)
  (commit `d989240`, Apache-2.0). Its Gazebo Classic plugins are converted to Gazebo Harmonic at launch time by
  `airb_simulation/robot_description.py`.
- Gazebo may log that a native mimic constraint is unsupported for the gripper. This is harmless: the second
  finger follows the first through ros2_control.
- **Simulation runs slowly:** the real-time factor is shown at the bottom right of the Gazebo window
  (`RTF`); at an RTF of 0.5 everything takes twice as long. To speed it up:
  - laptops: plug in and switch the power mode to *Balanced* or *Performance* (`powerprofilesctl set performance`),
  - laptops with an NVIDIA GPU (hybrid graphics): Gazebo may use the slower built-in GPU; run it on the NVIDIA GPU with
    `__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia ros2 launch ...`,
  - for evaluation runs, hide the Gazebo window with `gui:=false` (RViz still shows the robot); this alone
    can make the simulation two to three times faster.
- **Robot far off in RViz, "Detected jump back in time", or nothing moves:** nodes of an earlier run are
  still running and publish TF and `/clock` next to the new run. Stop the simulation with Ctrl+C in its
  terminal (closing the Gazebo window also stops the whole launch). To clean up leftovers:
  `pkill -f "gz sim"; pkill -f "ros-args"; ros2 daemon stop`, then relaunch.
