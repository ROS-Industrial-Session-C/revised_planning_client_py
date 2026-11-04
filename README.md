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

It waits for the server and a complete `/joint_states` message, then plans from the current joints
to `target_position` / `target_orientation` with the pipeline in `task_name`. All parameters are in
`config/revised_planning_client.yaml` and are listed in [config/README.md](config/README.md). A run
that works ends with `Planning succeeded: N trajectory states`. The yaml is read at launch, so editing
it needs no rebuild.

## 2. Example programs

A program file says what to plan: waypoints and the profile name that selects the planner settings.
Pass its name with `program:=<name>`:

```bash
ros2 launch revised_planning_client_py revised_planning_client.launch.py program:=three_waypoints
```

| Program | What it plans | `task_name` | Needs the box |
| --- | --- | --- | --- |
| `three_waypoints` | The tool passes three poses in order, close to the table. The shortest program: read it first. | `TrajOptPipeline` | no |
| `constraint_ee_down` | Six waypoints along a line with the tool pointing down; yaw is free. | `TrajOptPipeline` or `DescartesFPipeline` | no |
| `collision` | Round a box, with a collision-config variant chosen by `PROFILE`. | `FreespacePipeline` (OMPL variants) or `TrajOptPipeline` (TrajOpt variants) | yes, `scene:=collision_scene` |
| `whiteboard_write` | Writes text on a flat board. | any | no |

The planner profiles of an example are in `profiles/<name>.yaml` (`config/planner_profiles.yaml` if it
has none). Set `task_name` in `config/revised_planning_client.yaml` before launching. How to write a
program, what to look at in RViz and the known behaviours are in [programs/README.md](programs/README.md).
Adding a new program file needs one rebuild:

```bash
colcon build --symlink-install --packages-select revised_planning_client_py
```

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
was rejected or a service did not answer. The parameters are those of the scene file.

| Parameter | Meaning |
| --- | --- |
| `monitor_namespace` | Namespace of the server's environment monitor (`revised_planning_server`). |
| `request_timeout` | Seconds to wait for each service. |
| `modify_scene` | `add` or `remove`. |
| `collision_object_name` | Name of the link. Programs and profiles refer to it by name (`obstacle`). |
| `collision_object_shape` | `sphere`, `cylinder` or `box`. |
| `collision_object_size` | Sphere `[radius]`, cylinder `[radius, length]`, box `[x, y, z]`, in metres. |
| `collision_object_position` | `[x, y, z]` in `collision_object_parent`. |
| `collision_object_parent` | Link the object is attached to, for example `world` or `base_link`. |
| `collision_object_replace` | `true`: adding a name that already exists replaces it. `false`: that fails. |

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

| Parameter | Default | Meaning |
| --- | --- | --- |
| `trajectory_topic` | `/tesseract_joint_trajectory_workbench` | Topic the planned trajectory is read from. |
| `controller_action` | `/ur_arm_controller/follow_joint_trajectory` | Action the trajectory is sent to. |
| `joint_names` | the six UR joints | Joints the controller owns. |
| `start_tolerance` | `0.05` | Largest allowed joint distance, in radians, between the arm and the first waypoint. |
| `goal_time_tolerance` | `1.0` | Seconds the controller may take beyond the trajectory time. |
| `clear_after_success` | `true` | Forget the trajectory after a successful run, so it cannot be run twice. |
