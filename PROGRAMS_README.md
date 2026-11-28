# Programs

A program file says **what to plan**. The client (`revised_planning_client.py`) does the rest: it waits
for the server and the current joint positions, sends the request, and publishes the trajectory.

Running an example is explained in [Running the examples](#running-the-examples).

## Writing a program file

A program is a Python module in `revised_planning_client_py/programs/` with one function:

```python
def build_program(joint_names, start_positions, manipulator_info):
    ...
    return program      # a tesseract_planning_instruction_msgs/CompositeInstruction
```

The client calls it with the names and current positions of the arm's joints and the
`ManipulatorInfo` it built from its parameters (`manipulator`, `working_frame`, `tcp_frame`).
Read `three_waypoints.py` first, it is the shortest. Copy a file and change its waypoints.

## Program reference

All messages are in `tesseract_planning_instruction_msgs.msg`.

### CompositeInstruction (the program)

| Field | Meaning |
| --- | --- |
| `instructions` | the moves, planned in order. A flat list; nested programs are not supported |
| `manipulator_info` | default robot group, frame and tool point for the moves |
| `profile` | profile name for the program as a whole (`MinLengthTask`, the contact check, TrajOpt composite settings) |

### MoveInstruction (one move)

| Field | Meaning |
| --- | --- |
| `waypoint` | where to go: fill **exactly one** of `waypoint.cartesian`, `waypoint.joint`, `waypoint.state` (each a list; `append` one waypoint) |
| `move_type` | `MoveInstruction.FREESPACE` (default): the planner picks the way. `MoveInstruction.LINEAR`: the tool follows a straight line from the previous waypoint |
| `manipulator_info` | per-move override; if empty the program's is used |
| `profile` | profile name for this move (OMPL, Descartes, TrajOpt move settings); if empty the program's is used |

`MoveInstruction` is the only instruction type. Every program begins with `start_move`, a move to a
`StateWaypoint` built from `joint_names` and `start_positions` (the current joints from `/joint_states`),
because a planner plans from the previous waypoint and the first move has none. Then come `waypoint_1` /
`move_1`, `waypoint_2` / `move_2`, ... Copy the start block from any example. The client adds nothing.
The trajectory starts at `start_move`, not at the arm (see the guide, "The start waypoint").

### Waypoints

| Waypoint | Target | Fields you set |
| --- | --- | --- |
| `StateWaypoint` | a full joint state; `start_move` uses it | `joint_names`, `position` (also `velocity`, `acceleration`, `effort`, `time_from_start`) |
| `JointWaypoint` | a joint position as a goal, optionally with tolerances | `joint_names`, `position`, `lower_tolerance`, `upper_tolerance` |
| `CartesianWaypoint` | a tool pose | `transform.position` (x, y, z in metres), `transform.orientation` (unit quaternion x, y, z, w), `lower_tolerances`, `upper_tolerances` |

All have an optional `waypoint_name`. The examples here only use `StateWaypoint` and
`CartesianWaypoint`.

`CartesianWaypoint` poses are in `manipulator_info.working_frame`. Joint vectors must have one value
per name in `joint_names`.

### Tolerances

`lower_tolerances` and `upper_tolerances` are the allowed error below and above the target. For a
`CartesianWaypoint` each has 6 values: x, y, z in metres, then rotation about x, y, z in radians
(the tool's roll, pitch, yaw). Leave both at all zeros for an exact pose. A tolerance of
±2.4 rad on the last value frees the yaw (`constraint_ee_down.py`; a narrower band made TrajOpt fail). For a `JointWaypoint` they
are per-joint lists (empty means exact). The tolerances are only sent with the waypoint; whether a
planner uses them depends on its profile. Of the examples, `constraint_ee_down` uses them with TrajOpt.

### Minimal move

```python
waypoint = CartesianWaypoint()
waypoint.transform.position.x = 0.4          # metres, in working_frame
waypoint.transform.position.z = 0.45
waypoint.transform.orientation.y = 1.0       # (x, y, z, w) = (0, 1, 0, 0): tool z axis down
waypoint.transform.orientation.w = 0.0       # w defaults to 1.0, so set it: the quaternion must be unit length
move = MoveInstruction()
move.move_type = MoveInstruction.LINEAR
move.profile = PROFILE
move.waypoint.cartesian.append(waypoint)
program.instructions.append(move)
```

## Files of an example `<name>`

| File | Holds |
| --- | --- |
| `revised_planning_client_py/programs/<name>.py` | the program, and the name of the profile it uses (`PROFILE`) |
| `profiles/<name>_profile.yaml` | the planner settings that profile name selects (optional; `planner_profiles.yaml` if absent) |

The pipeline (`task_name`) is a client parameter and stays in `config/revised_planning_client.yaml`.
The scene object is added separately by the modify scene client; see [Running the examples](#running-the-examples).

The client checks that every profile name the program uses is defined in the profiles file.

## Profiles

* A profile is looked up by name. The program and each move name it (`PROFILE`); planner settings
  under a different name are sent but never read. In `profiles/constraint_ee_down_profile.yaml` the
  `MinLengthTask` entry must be called `EE_DOWN`, like the others, or the server uses its default.
* A margin set as `default_margin` applies to every pair of links, the arm's own included, and
  makes poses "in collision" or a hard constraint infeasible. The collision examples set margins
  between the box and each arm link instead (`pair_margins`).

## Running the examples

Every example is run the same way: set `task_name` for it in `config/revised_planning_client.yaml`,
add the box with the modify scene client if the example needs one, launch the client with the example's
name, and look at the result in RViz. The planner profiles of an example are in `profiles/<name>_profile.yaml`;
you do not edit them to switch examples. The package README explains the commands.

### 1. Set the pipeline and the scene

| Example | `task_name` | Box |
| --- | --- | --- |
| `three_waypoints` | `TrajOptPipeline` with `FREESPACE_TABLE`, from the ready pose: run `go_ready` first (`config:=go_ready.yaml`). `OMPLPipeline` and `FreespacePipeline` were unreliable, see PROGRAMS_TEST_RESULTS.md | none |
| `constraint_ee_down` | `TrajOptPipeline` (`DescartesFPipeline` to compare: it draws a straight line) | none |
| `whiteboard_write` | any | none |
| `collision` | `FreespacePipeline` for `SMALL_MARGIN`, `SAFE_MARGIN`, `CONTINUOUS` (also `CartesianPipeline`); `TrajOptPipeline` for `COST`, `CONSTRAINT`, `COST_AND_CONSTRAINT` | add it first (`scene:=collision_scene`) |
| `collision_waypoints` | `DescartesFPipeline` test: `collision` with ten Cartesian waypoints (same profiles, linked) | add it first (`scene:=collision_scene`) |

The box lives in the server's environment, so it stays after a run and applies to every later run,
including the examples that need none. Remove it before running those (`modify_scene:=remove`). The
box of the collision example is `scenes/collision_scene.yaml`; its profiles in `profiles/collision_profile.yaml` refer
to it by name (`collision-obstacle`; do not rename it):

```yaml
    modify_scene: add
    collision_object_replace: true       # adding it again replaces the box instead of failing
    collision_object_name: collision-obstacle
    collision_object_shape: box          # sphere, cylinder or box
    collision_object_size: [0.14, 0.14, 0.34]
    collision_object_position: [0.45, 0.00, 0.17]   # the box stands on the table
    collision_object_parent: base_link
```

To remove the box, run the modify scene client with `scene:=collision_scene modify_scene:=remove`.

### 2. Launch

Start the server and the trajectory conversion service first. For an example with a box, run the
modify scene client, then the planning client:

```bash
docker compose up -d revised_planning_server trajectory_conversion_service
# only for the examples with a box:
docker compose run --rm --no-deps revised_planning_client_py bash -lc \
  "source ~/.bashrc && ros2 launch revised_planning_client_py modify_scene_client.launch.py scene:=collision_scene"
docker compose run --rm --no-deps revised_planning_client_py bash -lc \
  "source ~/.bashrc && ros2 launch revised_planning_client_py revised_planning_client.launch.py"
```

`program` in the yaml is the name of a module in `revised_planning_client_py/programs/`:
`three_waypoints`, `constraint_ee_down`, `collision` or `whiteboard_write`. It is required.

Parameter files are read at launch, so editing the yaml or the program needs no rebuild. Adding a new
example file does (`colcon build --symlink-install --packages-select revised_planning_client_py`).

To keep your own scene objects out of the test, use a separate domain: start the server and the
conversion service and run the client with the same `ROS_DOMAIN_ID` (for example 77).

### 3. What to look at

| Example | In RViz |
| --- | --- |
| `three_waypoints` | the tool passes (-0.2, 0.7, 0.35), (-0.2, 0.4, 0.35) and (0.0, 0.4, 0.35) in order |
| `constraint_ee_down` | the tool points down along six waypoints at x = 0.35, z = 0.40. With TrajOpt the joints change quickly at waypoints 3 and 4; Descartes is straight |
| `collision` | the path goes round the box (it turns the tool down at the start pose, then translates to the target; set the start position in move 1 to your start pose). Edit `PROFILE` in the program: `SMALL_MARGIN`, `SAFE_MARGIN`, `CONTINUOUS` (`FreespacePipeline`; planning margin is always larger than the final check's; OMPL is random, run a variant a few times) or `COST`, `CONSTRAINT`, `COST_AND_CONSTRAINT` (`TrajOptPipeline`, TrajOpt alone) |

A run that works ends with `Planning succeeded: N trajectory states`. Without a Workbench subscribed
you then see `No tesseract_msgs/Trajectory subscriber`; that does not mean the plan failed.

### Writing a new example

1. Copy the program that is closest, `revised_planning_client_py/programs/<new>.py`, and change its moves.
2. Copy its profile file to `profiles/<new>_profile.yaml`, and keep the profile name in `PROFILE` the same as
   the name the profile entries are filed under. The client fails at start-up if a name is missing.
3. Set `task_name` in `config/revised_planning_client.yaml`; if it needs an object, set it in
   `config/modify_scene_client.yaml`.
4. Rebuild once, then set `program` and `profiles_file` in the yaml.

## Known behaviours

* `constraint_ee_down` with TrajOpt: the tool stays down, but the joints change quickly at waypoints 3
  and 4 (cause not established). Descartes draws a straight line.
* TrajOpt stops with `OPT_PENALTY_ITERATION_LIMIT` when the yaw band is narrower than about ±2.4 rad.
  Position and tilt tolerances are left at 0.
* The box of the collision examples stays in the scene after the run. `modify_scene: remove` in
  `config/modify_scene_client.yaml` takes it out.
