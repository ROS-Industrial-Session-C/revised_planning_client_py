# revised_planning_client_py

Python clients for the revised Tesseract planning server.

| Node | Job |
| --- | --- |
| `revised_planning_client` | Sends one planning goal (`GetMotionPlan`) and publishes the planned trajectory. |
| `modify_scene_client` | Adds or removes one object (box, sphere or cylinder) in the server's live environment. |
| `trajectory_executor` | Runs the latest planned trajectory on the controller when called. |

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

## 1. Planning client

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py
```

It waits for the server and a complete `/joint_states` message, then plans the program (section 2; empty `program` plans from the current joints to `target_position` / `target_orientation`)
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
| `three_waypoints` | The tool passes three poses in order, close to the table. The shortest program: read it first. |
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
ros2 launch revised_planning_client_py pick_and_place.launch.py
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
  -p modify_scene:=remove -p collision_object_name:=obstacle
```

## 4. Trajectory executor

```bash
ros2 run revised_planning_client_py trajectory_executor
```

It keeps the latest trajectory published on `trajectory_topic` and moves nothing until it is called, so
the plan can be checked in RViz first:

```bash
ros2 service call /trajectory_executor/execute std_srvs/srv/Trigger
ros2 service call /trajectory_executor/cancel std_srvs/srv/Trigger   # aborts a running motion
```

`execute` sends the trajectory to the controller's `FollowJointTrajectory` action. It is refused when no
trajectory was received, one is already running, the controller is not available, the trajectory joints
differ from `joint_names`, the waypoint times do not increase, or the arm is further than
`start_tolerance` from the first waypoint.

Its parameters (`trajectory_topic`, `controller_action`, `joint_names`, `start_tolerance`, `goal_time_tolerance`,
`clear_after_success`) have defaults in `trajectory_executor.py`.
