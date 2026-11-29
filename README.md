# revised_planning_client_py

Python clients for the revised Tesseract planning server.

| Node | Job |
| --- | --- |
| `revised_planning_client` | Sends one planning goal (`GetMotionPlan`) and publishes the planned trajectory. |
| `modify_scene_client` | Adds or removes one object (box, sphere or cylinder) in the server's live environment. |
| `trajectory_executor` | Runs the latest planned trajectory on the controller when called. |
| `planning_ui` | Window to build, preview and plan waypoint programs, see [docs/planning_ui/README.md](docs/planning_ui/README.md). Separate code (`planning_ui/`). |
| `planning_web` | The same in a browser (Viser), see [docs/planning_ui/WEB.md](docs/planning_ui/WEB.md). Separate code (`planning_web/`). |

The nodes are independent. The planning client never changes the scene, the modify scene client
never plans, and the executor only runs what was planned. A scene change goes into the server's **live** environment: it stays for every
later planning request until it is removed.

Run everything from the repository root (`tesseract_docker`). Start the server and the trajectory
conversion service first:

```bash
docker compose up -d revised_planning_server trajectory_conversion_service
```

Each command below runs one client in a one-off container; `<launch file>` stands for the launch
commands in the next sections.

```bash
docker compose run --rm --no-deps revised_planning_client_py bash -lc "source ~/.bashrc && <launch file>"
```

## Choosing the robot

Everything that belongs to the robot is in `robots/<robot>.yaml`: the manipulator group, frames, IK solver,
joint names, the controller action that drives it and `environment_name`, the environment the planning server
must be running. A task config (section 1) only says what to plan.

| Robot (`robot:=`) | Server environment | Manipulator | Controller action |
| --- | --- | --- | --- |
| `ur5e` (default) | `simple_ur_cell` | `ur_arm`, `tool0` | `/scaled_joint_trajectory_controller/follow_joint_trajectory` |
| `dual_fr3_left` | `dual_fr3_cell` | `left_arm`, `left_fr3_hand_tcp`, 7 joints | `/left_arm_controller/follow_joint_trajectory` |
| `dual_fr3_right` | `dual_fr3_cell` | `right_arm`, `right_fr3_hand_tcp`, 7 joints | `/right_arm_controller/follow_joint_trajectory` |
| `dual_fr3_both` | `dual_fr3_cell` | `both_arms`, 14 joints | none: the server rejects the group ("Groups with multiple chains"), plan-only |

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py                                                      # ur5e
ros2 launch revised_planning_client_py revised_planning_client.launch.py robot:=dual_fr3_left config:=dual_fr3_joint_target_client.yaml
```

The robot file is passed first, so a value in the task config overrides it. The robot values have **no defaults** in
the nodes: a node started without a robot file stops and names the missing parameter. The client also asks the
server for its environment name before planning and stops with a clear message when it is another one (the
server runs `dual_fr3_cell`, the robot file expects `simple_ur_cell`); set `environment_name` to an empty
string to skip that check. A new robot is a new file in `robots/` (it needs one rebuild, like a new config).
Switching the server to another robot is `ROBOT_DESCRIPTIONS_IMAGE` in the planning server's `docker/.env`.

## 1. Planning client

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py
```

It uses `robot:=` (default `ur5e`) and waits for the server and a complete `/joint_states` message, then plans the program (section 2; empty `program` plans from the current joints to `target_position` / `target_orientation`)
with the pipeline in `task_name`. All parameters are in
`config/revised_planning_client.yaml` and are listed in [config/README.md](config/README.md). A run
that works ends with `Planning succeeded: N trajectory states`. The yaml is read at launch, so editing
it needs no rebuild.

## 2. Example programs

A program (a module in `revised_planning_client_py/programs/`) says what to plan: waypoints and the profile name that selects the planner settings.
Set `program` (and `profiles_file`, `trajectory_name`) in `config/revised_planning_client.yaml`, then launch:

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py
```

| Program | What it plans |
| --- | --- |
| `go_ready` | One joint move to the ready pose (UR5e). Run it before `three_waypoints` (`config:=go_ready.yaml`). |
| `three_waypoints` | The tool passes three poses in order, close to the table. The shortest program: read it first. Plan it from the ready pose. |
| `constraint_ee_down` | Six waypoints along a line with the tool pointing down; yaw is free. |
| `collision` | Round a box, with a collision-config variant chosen by `PROFILE`. |
| `whiteboard_write` | Writes text on a flat board. |

The planner profiles of an example are in `profiles/<name>_profile.yaml` (`config/planner_profiles.yaml` if it
has none). Set `task_name` (the pipeline) in `config/revised_planning_client.yaml` before launching, and for
`collision` add its box first with `scene:=collision_scene` (see section 3).
Adding a new program file needs one rebuild:

```bash
colcon build --symlink-install --packages-select revised_planning_client_py
```

### Pick and place example

`examples/pick_and_place.py` adds a box to the scene, plans a pick, attaches the box to the tool, plans a
place and detaches it. Start the server, the conversion service and (for `execute_trajectories`) the executor, then:

```bash
ros2 launch revised_planning_client_py pick_and_place.launch.py   # robot:=ur5e by default; its own yaml is read after the robot file
```

It runs in stages: before each one (remove the box, add it, plan the pick, execute the pick, attach, plan the place,
execute the place, detach) it waits, and Enter continues or `c` + Enter cancels. Planned trajectories appear in the
Workbench first, so check them before pressing Enter at an execute stage.

Its settings are in `examples/config/pick_and_place.yaml` (a new file needs one rebuild, as above). The yaml has
`execute_trajectories: false`, so it only plans and shows the trajectories in RViz. If you set it to `true`, the two
execute stages run the trajectory on WHATEVER action server the executor is configured with (its `controller_action`
parameter; by default the real robot's scaled joint trajectory controller). The example does not choose or check it, so
check the executor's `controller_action` first.

## 3. Modify scene client

Run it **before** the planning client when a plan needs an object in the scene (the `collision`
program needs the box). A program's scene is the file `scenes/<name>.yaml`:

```bash
ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene
ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene modify_scene:=remove
```

Without `scene:` it reads `config/modify_scene_client.yaml`. A new scene is a copy of
`scenes/collision_scene.yaml`; adding a file needs one rebuild.

It reads the environment's name from `/<monitor_namespace>/get_tesseract_information`, sends the change
to `/<monitor_namespace>/modify_tesseract` and exits: code 0 once the environment accepted it, 1 if it
was rejected or a service did not answer. The parameters (object name, shape, size, position, parent, `modify_scene`) are in `config/modify_scene_client.yaml`
and in each scene file.

To remove the object, set `modify_scene: remove` (only the name is used) and run it once. Parameters can
also be overridden without editing the yaml:

```bash
ros2 run revised_planning_client_py modify_scene_client --ros-args \
  -p modify_scene:=remove -p collision_object_name:=collision-obstacle
```

`collision_object_orientation` (roll, pitch, yaw in rad, in the parent; default 0, 0, 0) turns an
added object. The planning web UI's **Scene** tab adds, moves and removes the same kind of objects and
reads and writes `scenes/*.yaml` (see [WEB.md](docs/planning_ui/WEB.md#scene)).

## 4. Trajectory executor

```bash
ros2 launch revised_planning_client_py trajectory_executor.launch.py                               # ur5e
ros2 launch revised_planning_client_py trajectory_executor.launch.py robot:=dual_fr3_left name:=left_executor
```

**The executor moves nothing unless started with `allow_execution:=true`** (in the root compose:
`ALLOW_EXECUTION=1`). The joints and `start_tolerance` come from the robot file (`robot:=`, default
`ur5e`); there is no default without it, so `ros2 run … trajectory_executor` alone stops. `name:=`
sets the node name and so the service names (`/left_executor/execute`). In the root compose,
`ROBOT=dual_fr3_left docker compose up -d trajectory_executor` starts it for an arm. Dual arm
execution is not handled: each executor allows one motion, but two executors can move two arms at once.

It keeps the latest trajectory published on `trajectory_topic` and moves nothing until it is asked:

```bash
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger          # /<name>/execute with name:=
ros2 service call /trajectory_executor/cancel std_srvs/srv/Trigger           # cancels the motion
```

It also offers the action `/trajectory_executor/follow_joint_trajectory` (`control_msgs/FollowJointTrajectory`),
which runs the trajectory in the goal, with the same checks; the planning web UI uses it. A refused
goal is aborted with the reason in `error_string`.

**Controller:** it asks `controller_manager` for the **active** controller that commands the robot
file's joints (`JointTrajectoryController` or UR's `ScaledJointTrajectoryController`). It never
switches controllers. An action that exists does not mean its controller is active. The robot file's
`controller_action` is only used to tell a plan-only robot (empty).

**A motion is refused** when execution is disabled; one is already running; no single supported
controller is active; the joint states are old or missing; the robot is moving; the trajectory's
joints differ from the robot file's, its times do not increase, a value is not a number or it does
not start at rest; or a joint is more than `start_tolerance` (0.01 rad) from the first state. For a
UR whose hardware is not `mock_components`, the External Control program must run, the robot mode
must be `RUNNING` and the safety mode `NORMAL` or `REDUCED` (**not tested on a real robot**).

The trajectory controller has no start tolerance of its own; its `constraints.<joint>.trajectory`
(0.4 to 0.5 rad on the UR) applies to the tracking error during the motion. The first state of the
trajectory (time 0) is sent, so `start_tolerance` bounds the step the robot is asked to make.

**What it does not check:** the planning scene (the web UI checks it before sending), and the path
between states. It sends positions and velocities, so the controller follows a cubic spline between
the states, while Tesseract's interpolated contact check does not check that exact timed curve; the
difference has not been measured.

**Cancel is not an emergency stop.** By default the controller holds the position at once
(`constraints.decelerate_on_cancel: false` on the UR mock). Closing a client does not stop a motion.
Stopping the executor cancels its motion first (on `SIGINT` or `SIGTERM`; the compose service stops
with `SIGINT`), but **a killed or crashed executor leaves the motion running**, and a restarted one
cannot cancel it (it refuses new motions while the robot moves). Another client sending a goal to the
controller replaces the motion; the executor then reports it as failed.

**Unknown state:** when the controller cannot be reached for 5 s, or was restarted, the goal is
aborted to the client with `unknown: …`. The executor keeps the motion claimed, so no other can
start, and keeps asking the controller to cancel it (also on `~/cancel`) until the controller reports
a result or says that it has no such goal. If it stays like this, check the robot, then restart the
executor. On a real UR, a motion is cancelled as soon as the program stops or the modes leave
`RUNNING` / `NORMAL` or `REDUCED`, so that it does not resume later (**not tested on a real robot**).

`~/status` (`diagnostic_msgs/DiagnosticStatus`, latched) says whether a motion could start and why
not, with the controller, the hardware plugin, speed scaling and the UR modes.

Other parameters (`still_velocity`, `joint_state_max_age`, `goal_time_tolerance`,
`clear_after_success`, `trajectory_topic`, `controller_manager`) have defaults in
`trajectory_executor.py`.

A **failed** planning run publishes nothing, so the executor still holds the plan from before it. If the
arm has not moved since, `~/execute` runs that older plan. After a failed run, plan again before you
call it.

### With the planning server of `revised_planning_server/docker`

That compose file starts the planning server, the conversion service and RViz, but no client and no
executor. Start those two from the repository root (`tesseract_docker`), with the robot or mock running.
Keep `--no-deps`: without it `revised_planning_client_py` also starts the old server of this compose file.

```bash
export CURRENT_UID="$(id -u):$(id -g)"
ALLOW_EXECUTION=1 docker compose -f compose.run.yaml up -d --no-deps trajectory_executor revised_planning_client_shell
docker exec -it tesseract_revised_planning_client_shell bash
```

After a change of branch or a new file, build in that shell (if `colcon` cannot copy a file that no
longer exists, remove `build/revised_planning_client_py` and `install/revised_planning_client_py`):

```bash
colcon build --symlink-install --packages-select revised_planning_client_py
source install/setup.bash
```

The executor must be running **before** you plan: the client publishes the trajectory once and exits.
Then, in the same shell, run these one line at a time and call `execute` only after
`Published the native Tesseract Workbench trajectory`:

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py config:=go_ready.yaml
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger
ros2 launch revised_planning_client_py revised_planning_client.launch.py     # three_waypoints
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger
```

Wait for `Trajectory executed` (`docker logs -f tesseract_trajectory_executor`) before planning the next
move. `execute` returns as soon as the trajectory is sent. With the arm already at the ready pose, the
`go_ready` plan lasts 0 s and `execute` refuses it; continue with `three_waypoints`.

Restart the executor after a change of its code (`docker restart tesseract_trajectory_executor`), and
stop both with `docker compose -f compose.run.yaml rm -sf trajectory_executor revised_planning_client_shell`.
