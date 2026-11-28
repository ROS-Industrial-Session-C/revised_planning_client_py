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

## 4. Trajectory executor

```bash
ros2 launch revised_planning_client_py trajectory_executor.launch.py                               # ur5e
ros2 launch revised_planning_client_py trajectory_executor.launch.py robot:=dual_fr3_left name:=left_executor
```

The joints and the controller action come from the robot file (`robot:=`, default `ur5e`); there is no default
without it, so `ros2 run … trajectory_executor` alone stops. `name:=` sets the node name and so the service
names (`/left_executor/execute`): give each FR3 arm its own executor. In the root compose,
`ROBOT=dual_fr3_left docker compose up -d trajectory_executor` starts it for an arm.

It keeps the latest trajectory published on `trajectory_topic` and moves nothing until it is called, so
the plan can be checked in RViz first:

```bash
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger          # /<name>/execute with name:=
ros2 service call /trajectory_executor/cancel std_srvs/srv/Trigger           # aborts a running motion
```

`execute` sends the trajectory to the controller's `FollowJointTrajectory` action. It is refused when no
trajectory was received, one is already running, the controller is not available, the trajectory joints
differ from `joint_names`, the waypoint times do not increase, or the arm is further than
`start_tolerance` from the first waypoint.

Its parameters (`trajectory_topic`, `controller_action`, `joint_names`, `start_tolerance`, `goal_time_tolerance`,
`clear_after_success`) have defaults in `trajectory_executor.py`.

A cancelled run is logged as cancelled, not as executed.

A **failed** planning run publishes nothing, so the executor still holds the plan from before it. If the
arm has not moved since, `execute` runs that older plan. After a failed run, plan again before you
call `execute`.

### With the planning server of `revised_planning_server/docker`

That compose file starts the planning server, the conversion service and RViz, but no client and no
executor. Start those two from the repository root (`tesseract_docker`), with the robot or mock running.
Keep `--no-deps`: without it `revised_planning_client_py` also starts the old server of this compose file.

```bash
export CURRENT_UID="$(id -u):$(id -g)"
docker compose -f compose.run.yaml up -d --no-deps trajectory_executor revised_planning_client_shell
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
