<!-- Copilot-assisted documentation: workspace setup, RL, collision and mapping. -->
# BlueROV simulation

The existing BlueROV2 model and cascaded PID controller can be run with ROS 2
Humble and Gazebo Fortress. From the workspace root, install
`ros-humble-simple-launch`, `ros-humble-slider-publisher`, and
`ros-humble-mavros-msgs`. The BlueROV packages are grouped in `src/bluerov`;
place these source dependencies there alongside `bluerov_rl`:

- https://github.com/CentraleNantesROV/auv_control
- https://github.com/CentraleNantesROV/thruster_manager
- https://github.com/oKermorgant/pose_to_tf

Build and source the workspace:

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src/bluerov --packages-up-to bluerov_rl pose_to_tf
source install/setup.bash
```

## Ollama and DQN launches

Build the launch packages from the workspace root and source them in each
new terminal:

```bash
source /opt/ros/humble/setup.bash
colcon build --base-paths src/bluerov --packages-up-to bluerov_agent bluerov_ollama
source install/setup.bash
```

The Ollama launch requires the Python `ollama` package and a local Ollama
server with `llama3.2` already installed. Check `ollama list` and, if the
server is not already running, start `ollama serve` in another terminal.
No model download is performed by the launch:

```bash
ros2 launch bluerov_ollama ollama_gazebo_launch.py
```

This starts the world, vehicle, PID controller, RL action controller and
Ollama node. The Ollama node connects only to `127.0.0.1:11434`, and waits
for an acknowledged goal and a stopped vehicle before sending the next
action. It stops sending commands if an action fails or cannot settle.

The DQN launches also require the Python compatibility overlay described
below. After sourcing the workspace, enable it:

```bash
export PYTHONPATH="$PWD/.bluerov-python${PYTHONPATH:+:$PYTHONPATH}"
```

Train headlessly and save to a **new** path:

```bash
ros2 launch bluerov_agent training_launch.py \
  episodes:=3 max_steps_per_episode:=10 batch_size:=1 \
  model_path:="$PWD/my_dqn.keras"
```

This starts and restarts its own Gazebo physics server; it does not open a
Gazebo GUI. It is not simulator-free training. The example uses a small
batch to demonstrate learning; it does not guarantee a useful policy.
The model file must not already exist. Alternatively omit `model_path` to
create a uniquely named checkpoint in the current directory.

Demonstrate an existing checkpoint with a Gazebo window:

```bash
ros2 launch bluerov_agent demonstration_launch.py \
  model_path:="$PWD/my_dqn.keras" max_steps_per_episode:=10
```

Demonstration loads the checkpoint with exploration disabled. It does not
train or save over the checkpoint, and stops after the step limit or a
collision. Both visual launches accept `gui:=false` for headless operation.
All three accept `world:=/absolute/path/to/world.sdf`. A GUI requires a
working desktop display. The agent demonstration assumes the standard spawn
at `(1, 0, -1.5)`.

Run only one of these launches in a ROS domain at a time; they publish to the
same robot topics and send competing goals. For separate simultaneous runs,
use distinct `ROS_DOMAIN_ID` and `IGN_PARTITION` values. Stop with Ctrl-C.
The short launch smoke tests exercised Gazebo without a GUI; Gazebo Fortress
can report a bridge or launcher error while shutting down.

## Headless episode environment

Launch the physics server, robot, state publisher and RL controller without
the Gazebo GUI, RViz or sliders:

```bash
ros2 launch bluerov_rl training_environment_launch.py
```

To select an SDF world, pass its absolute path:

```bash
ros2 launch bluerov_rl training_environment_launch.py world:=/path/to/world.sdf
```

The SDF must contain exactly one named world, with the Gazebo physics,
user-commands and sensor systems needed by the vehicle. It must also have
suitable water, collision geometry and a clear spawn area. The vehicle is
spawned at x=1, y=0, z=-1.5 m, with zero roll, pitch and yaw. The controller
then starts holding the pose, so the actual position and velocity can change
while it settles. Check `/bluerov2/odom`, `/state_location`, and
`/bluerov2/collision` before starting an episode.

The training environment launch uses an unbounded 1 m x/y grid so a different
world is not silently restricted to the demo pool. The grid only describes
position; it does not infer world boundaries or obstacles from the SDF.
Depth is still represented as -1.5 m, and the RL motion controller still
targets that depth. To retain the demo pool bounds, add
`limit_to_demo_pool:=true`. The existing `world_launch.py` remains bounded by
default; when selecting a different world through it, set
`limit_to_demo_pool:=false` unless the demo bounds apply.

For a fresh episode, stop the entire environment launch and start it again
with the same arguments. This recreates the physics, vehicle, PID controller,
RL motion goal and heading reference instead of preserving the previous
episode's controller state. A Gazebo world reset alone does not return this
dynamically spawned vehicle to its original pose. Do not run two environment
launches in the same Gazebo partition or publish competing commands.

### Agent-managed episodes

Build the agent too:

```bash
colcon build --base-paths src/bluerov --packages-up-to bluerov_agent
source install/setup.bash
```

In this workspace, the installed TensorFlow and system Python packages have
incompatible NumPy dependencies. An isolated compatibility overlay has been
installed at `.bluerov-python`; enable it from the workspace root with:

```bash
export PYTHONPATH="$PWD/.bluerov-python${PYTHONPATH:+:$PYTHONPATH}"
```

To recreate this overlay, with TensorFlow already installed, run:

```bash
python3 -m pip install --target "$PWD/.bluerov-python" \
  -r src/bluerov/bluerov_agent/requirements-ros-compat.txt
```

The overlay does not modify the system or user-site packages. This mixed ROS
and pip environment may still emit a Matplotlib 3D-import warning; 3D plots
are not used by the agent.

To start the agent and its managed headless environment together:

```bash
ros2 run bluerov_agent rl_agent --ros-args \
  -p managed_environment:=true -p "world:=/path/to/world.sdf"
```

Omit the `world` parameter for the demo world. The managed environment uses
the unbounded grid described above. It creates a private Gazebo partition for
each agent, overriding `IGN_PARTITION` for its child processes and logging
the selected partition. To inspect its Gazebo topics, set `IGN_PARTITION` to
that logged value in a separate terminal. Set a unique `ROS_DOMAIN_ID` if
other ROS simulations use the same topics. Do not start the separate
environment launch in the same ROS domain at the same time.

To run the training loop instead of only starting the environment:

```bash
ros2 run bluerov_agent rl_agent --ros-args \
  -p train:=true -p episodes:=3 -p max_steps_per_episode:=10
```

Training starts and owns the headless environment automatically; do not
launch a separate world or controller. It disables the unused camera image
bridge during training; the standalone environment retains it by default.
The `world` parameter is optional as
above. Each episode restarts the world and controller, waits for a settled,
collision-free starting pose, then selects actions and processes ROS
observations until a collision or the step limit. The limit is a time-limit
truncation, not a collision-terminal transition.

The agent sends actions through `/bluerov2/rl_action`
(`bluerov_interfaces/srv/SetRLAction`) and waits for the controller to
acknowledge the actual pose goal. It then waits for fresh odometry and state
showing the vehicle within 0.12 m and 0.12 rad of the goal, with linear and
angular speeds at most 0.04, continuously for one wall-clock second. A
collision ends the step with a -10 reward; otherwise each newly visited cell
earns +1. A rejected action, missing observations or action timeout aborts
training without recording an unconfirmed transition. Do not send competing
pose or `/rl_command` messages during training.

Defaults are three episodes, ten steps per episode, a 90-second wall-clock
action timeout and a replay batch size of 64. Override these with ROS
parameters `episodes`, `max_steps_per_episode`, `action_timeout_sec` and
`batch_size`. Learning begins once replay has more transitions than the batch
size, so a short run with the default batch size may collect data without
updating the network. The DQN and replay buffer persist between episodes in
the same process. Gazebo Fortress may log that its launcher received SIGTERM
while the environment is being stopped for a reset; check the episode summary
or agent error to distinguish this from a failed training step.

After each completed episode, the model is saved as a uniquely named
`dqn_training_*.keras` in the current directory. Set `model_path` to choose a
new `.keras` or `.h5` path; an existing file is never overwritten at startup.
The model file does **not** save replay memory or epsilon, and training does
not automatically resume from it. The inputs are grid x, grid y and heading;
the model is not given the SDF geometry or visited-cell history directly.
This is a headless **Gazebo simulation**, not a simulator-free model.

In a new terminal, source both setup files and start the ocean and robot:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch bluerov_rl world_launch.py
```

The world comes from `bluerov2_description/urdf/demo_world.sdf`. Rebuild
`bluerov2_description` after editing it so the installed world is updated.
Its pool interior is 25 m by 25 m (x=-0.5 to 24.5 m, y=-2.5 to 22.5 m);
the water surface is at z=0 and the floor is at z=-3 m. The walls extend
1 m above the surface. All three gates span the surface and floor; the far
gate is at x=23, y=20 m to fit inside the pool.
This workspace's duplicate `src/bluerov2` tree is excluded from colcon
discovery by `src/bluerov2/COLCON_IGNORE`; the original files remain intact.
Build the packages in `src/bluerov`, not the excluded duplicates.

In another terminal, source the same setup files and start the controller:

```bash
ros2 launch bluerov2_control cascaded_pids_launch.py rviz:=false
```

The pose sliders immediately publish their initial setpoint: x=0, y=0,
z=-9.5 m in the world frame. Adjust them to the desired position; the robot
starts at x=1, y=0, z=-1.5 m. Close the slider window to stop publishing.
The controller stops commanding thrust after a pose setpoint has not been
received for one simulated second. The separate tilt sliders control the
camera.

## RL state location

The world launch publishes `/state_location` (`bluerov_interfaces/msg/StateLocation`)
at 10 Hz in simulated time. Its `point.x` and `point.y` are the center of the 1 m square
containing the sub, in the `world` frame; z is fixed at -1.5 m for the 2D
grid, not the sub's measured depth. It uses the ground-truth `world` to
`bluerov2/base_link` transform and carries its timestamp. The node does not
publish while simulation is paused, if the position is outside the pool grid,
or if the transform is unavailable, more than one second old, from the future,
or non-finite, or if its orientation is invalid. Missing messages must not be
treated as a position. It does not
publish an obstacle map.

`heading` is an integer 0 through 7 in 45-degree sectors, relative to the
first valid in-bounds orientation observed when the node starts. Heading 0 is
that direction, 2 is 90 degrees right (clockwise), 4 is opposite, and 6 is
90 degrees left. Intermediate values represent 45-degree steps; angles are
rounded to the nearest sector, with boundaries assigned clockwise. The
reference remains fixed for the node's lifetime, including simulation time
resets; restarting the node establishes a new reference. This heading is
independent of the sub's grid location.

This custom message replaces the former `geometry_msgs/msg/PointStamped` type;
rebuild and restart both publisher and subscribers.

To turn a position into a one-meter-square RL state, check the half-open pool
bounds -0.5 <= x < 24.5 and -2.5 <= y < 22.5, then compute
`column = floor(x + 0.5)`, `row = floor(y + 2.5)`, and
`state_id = row * 25 + column`. This gives IDs 0 through 624; cell centers are
`(column, row - 2)`, which is what the topic publishes. At a shared cell edge,
the cell with the larger x or y index is selected. Update the formula if the
pool walls move.

```bash
ros2 topic echo /state_location
```

## RL motion actions

To enable the RL interface, launch the ocean as above, then replace the
standard controller launch with:

```bash
ros2 launch bluerov_rl rl_control_launch.py rviz:=false
```

The launch includes the controller and disables its sliders by default. Do not
run another controller, pose slider, or pose publisher alongside it: they would
compete for `/bluerov2/cmd_pose`. The bridge subscribes to the **absolute**
topic `/rl_command` (`std_msgs/msg/Int8MultiArray`). Send exactly three
integers, each -1, 0, or 1:

```text
[y_forward, x_left, yaw_left]
```

Positive `y_forward` moves 1 m forward, positive `x_left` moves 1 m left, and
positive `yaw_left` turns 45 degrees counterclockwise; negative values move or
turn in the opposite direction. Zero means no step on that axis. Forward and
left are relative to the vehicle's current heading; in ROS body coordinates,
forward is +x and left is +y. Combined translations use the heading *before*
the turn. For example, move forward and turn left:

```bash
ros2 topic pub --once /rl_command std_msgs/msg/Int8MultiArray \
  "{data: [1, 0, 1]}"
```

Each message is one action, not a velocity to stream. Every action replaces
the previous goal with a step from the **current measured pose**, even if the
previous goal has not been reached. The bridge holds its latest goal at 10 Hz,
including z=-1.5 m and level roll and pitch, using the existing PID gains; it
does not convert actions into gains. Before the first action it holds the
current horizontal pose and heading at z=-1.5 m. `[0, 0, 0]` sets a new hold
goal at the current pose, rather than instantly stopping motion.

The bridge uses the `world` to `bluerov2/base_link` ground-truth transform.
It rejects malformed actions and actions without a fresh transform, logging
the reason. If TF becomes unavailable or stale, it clears the old goal and
stops publishing; after recovery it holds the newly measured pose rather than
resuming the old goal. It also clears the goal after a backwards simulation
time jump. The PID controller stops commanding thrust after its pose input
times out, so depth is not guaranteed if the bridge or TF stops.

This replaces the previous `/bluerov2/RL_command` PID-gain interface; that
topic and its 12-value packets are no longer accepted. Check `/bluerov2/cmd_pose` and
`/bluerov2/odom` to observe the commanded and measured poses; monitor
convergence before sending the next action if discrete steps are desired.
The topic itself has no acknowledgement; the training loop uses the separate
acknowledged service described above.

For headless use, add `gui:=false` to the world launch and use
`sliders:=false rviz:=false` for the controller. Publish pose goals
continuously, for example:

```bash
ros2 topic pub -r 10 /bluerov2/cmd_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'world'}, pose: {position: {x: 2.0, y: 0.0, z: -1.5}, orientation: {w: 1.0}}}"
```

Stop publishing with Ctrl-C. The simulated pose is available on
`/bluerov2/odom` and the controller's individual commands on
`/bluerov2/cmd_thruster1` through `/bluerov2/cmd_thruster6`.

## Collision status

The world launch publishes `/bluerov2/collision` as `std_msgs/msg/Bool`:
`true` while the simulated hull collision geometry touches another collision
object, and `false` otherwise. Observe it with:

```bash
ros2 topic echo /bluerov2/collision
```

The Gazebo system publishes on each running physics step (nominally 100 Hz in
simulation time). No status is published while simulation is paused or if the
plugin or ROS bridge is unavailable; a missing message must not be interpreted
as `false`. Contacts can be brief, so an RL subscriber should latch any `true`
until it terminates and resets its episode.

This uses Gazebo physics contacts, not sonar returns. The current model has a
box collision geometry for the base; its thrusters and sensors do not have
separate collision geometries, so visual-only impacts outside that box are
not detected. The water plane is visual-only and does not produce contacts.

The collision plugin library path was added by Copilot to
`bluerov2_description/hooks/resource_paths.dsv.in`; that file has no comment
syntax, so its change is documented here instead.

## Ping360-style mapping

Install the RTAB-Map ROS 2 packages, RViz, and the dependencies in
`package.xml`, then rebuild using the scoped build above. Source both setup
files in each terminal. Start the world with the additional sensor enabled:

```bash
ros2 launch bluerov_rl world_launch.py ping360:=true
```

In another terminal start the controller without pose sliders, and in a third
terminal continuously publish a pose to hold the ROV near its starting depth:

```bash
ros2 launch bluerov2_control cascaded_pids_launch.py sliders:=false rviz:=false
```

```bash
ros2 topic pub -r 10 /bluerov2/cmd_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: 'world'}, pose: {position: {x: 1.0, y: 0.0, z: -1.5}, orientation: {w: 1.0}}}"
```

In another terminal start the sweep processor, RTAB-Map, and RViz:

```bash
ros2 launch bluerov_rl ping360_mapping_launch.py
```

In RViz, **BlueROV** shows the robot's visual model and **Link frames** shows
the published TF axes and names, including the base, thrusters, and sensors.
Links without a visual mesh are visible through their TF frames. These displays
can be toggled in the Displays panel. Orange points are the latest completed
sweep, cyan is the current return, and green points are RTAB-Map's accumulated
cloud; the occupancy grid
can be enabled in the Displays panel. The relevant topics are `/bluerov2/ping360/beam`,
`/bluerov2/ping360/cloud`, `/rtabmap/cloud_map`, and `/rtabmap/map`. It takes
about 16 simulated seconds to produce the first full sweep. RTAB-Map can warn
about not receiving data for five seconds between sweeps; that is expected at
this scan rate. Simulated time can run slower than wall time, and dropped
sensor messages or unavailable transforms lengthen a sweep.

RTAB-Map loads and saves `~/.ros/ping360_mapping.db`. Choose a different path
for a fresh or separate mapping session without deleting an existing map:

```bash
ros2 launch bluerov_rl ping360_mapping_launch.py database_path:=/tmp/my_ping360_map.db
```

This is a **geometric approximation**, not an acoustic simulator: a 25 Hz
GPU-ray source samples three azimuths spanning 1.8 degrees and 13 elevations
across 25 degrees. Each 0.9-degree step selects the nearest ray return and
projects its range onto the horizontal beam center. There are 400 steps per
rotation, a 0.75-20 m modeled range, and Gaussian range noise. No return
means no point. The real Ping360 has a 2-degree beam width and up to 50 m
range; intensity, multipath, and its communication protocol are not modeled.
This is a 2D range approximation, not an elevation-resolving 3D sonar. Sweep
motion compensation and RTAB-Map odometry use ideal Gazebo ground-truth TF,
so this is not independent sonar-only localization.

GPU rays can also hit visual surfaces, including the water plane: the
uncontrolled ROV floats upward and can see nearby surface returns instead of
the gate. Keep it underwater and interpret the map accordingly. On some
graphics drivers RViz's occupancy-grid shader reports an OpenGL error, so
**RTAB-Map grid** is disabled by default. You can enable it in RViz; if it
does not render, use **RTAB-Map cloud** and **Ping360 sweep** instead. The
map is still published on `/rtabmap/map`.

When launching from the VS Code Snap's integrated terminal, Gazebo and the
sliders may crash because they inherit Snap GTK settings. In each launch
terminal, before running ROS commands, restore the host GTK environment:

```bash
unset GSETTINGS_SCHEMA_DIR GTK_PATH GTK_EXE_PREFIX GTK_IM_MODULE_FILE
if [ -n "$XDG_DATA_DIRS_VSCODE_SNAP_ORIG" ]; then
  export XDG_DATA_DIRS="$XDG_DATA_DIRS_VSCODE_SNAP_ORIG"
fi
```
