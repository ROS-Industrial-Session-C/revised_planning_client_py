# Revised planning client configuration

The `revised_planning_client.yaml` file configures the structured Python
planning client. The launch file loads this configuration for the node named
`revised_planning_client`.

The robot values (`manipulator`, `working_frame`, `tcp_frame`, `manipulator_ik_solver`, `joint_names`, `environment_name`)
are not set in the task configs any more: they are in `../robots/<robot>.yaml`, chosen with the launch argument
`robot:=` (default `ur5e`), see the README. A value set in a task config still overrides the robot file; the older
`demo*.yaml` and `dual_fr3_{left,right,both}.yaml` configs still carry their own robot values this way.

## YAML structure

ROS parameters must be nested below the exact node name and the
`ros__parameters` key:

```yaml
revised_planning_client:
  ros__parameters:
    program: three_waypoints
    profiles_file: config/planner_profiles.yaml
    trajectory_name: three_waypoints
    action_name: tesseract_get_structured_motion_plan
    trajectory_output: tesseract
    legacy_trajectory_topic: /legacy_joint_trajectory_workbench
    tesseract_trajectory_topic: /tesseract_joint_trajectory_workbench
    trajectory_conversion_service: /trajectory_conversion/ros_to_tesseract
    trajectory_conversion_timeout: 5.0
    monitor_namespace: tesseract_client_py
    task_name: TrajOptPipeline
    executor_name: TaskflowExecutor
    manipulator: ur_arm
    working_frame: base_link
    tcp_frame: tool0
    joint_names:
      - shoulder_pan_joint
      - shoulder_lift_joint
      - elbow_joint
      - wrist_1_joint
      - wrist_2_joint
      - wrist_3_joint
    target_position: [0.4, -0.20, 0.45]
    target_orientation: [0.0, 1.0, 0.0, 0.0]
    linear: false
    request_timeout: 90.0
```

## Parameter reference

| Parameter | Description |
| --- | --- |
| `action_name` | Name of the structured `GetMotionPlan` action provided by the planning server. |
| `trajectory_output` | Output format: `tesseract` for Tesseract Workbench or `legacy` for a standard `JointTrajectory`. |
| `legacy_trajectory_topic` | Topic used when `trajectory_output` is `legacy`. |
| `tesseract_trajectory_topic` | Topic used when `trajectory_output` is `tesseract`. |
| `trajectory_conversion_service` | Service that converts a standard joint trajectory into a Tesseract trajectory message. |
| `trajectory_conversion_timeout` | Maximum time, in seconds, to wait for trajectory conversion. |
| `monitor_namespace` | Tesseract environment-monitor namespace associated with the published trajectory. |
| `task_name` | Task Composer pipeline selected for planning. Prefer one of the `*Pipeline` entries above. |
| `executor_name` | Task Composer executor. The provided configuration uses `TaskflowExecutor`. |
| `manipulator` | Manipulator group defined in the robot SRDF. |
| `working_frame` | Reference frame used for the Cartesian target. |
| `tcp_frame` | Tool-center-point frame used for the Cartesian target. |
| `joint_names` | Complete ordered list of joints used to build the start waypoint. |
| `target_position` | Target position `[x, y, z]` in metres. Used only when `program` is empty (`start_to_target`). |
| `target_orientation` | Target quaternion `[x, y, z, w]`, normalized by the program. Used only when `program` is empty. |
| `linear` | `true` plans the target as a linear move, `false` as freespace. Used only when `program` is empty. |
| `request_timeout` | Maximum time, in seconds, to wait for the server, joint state, or planning result. |
| `program` | Name of a module in `revised_planning_client_py/programs/` that builds the motion program. Empty runs `start_to_target`: from the current joints to `target_position` / `target_orientation`. |
| `trajectory_name` | Label shown before the pipeline name in the rviz trajectory list. Empty uses `program`. |
| `profiles_file` | Planner profiles YAML sent with every request, relative to the installed package folder (`config/planner_profiles.yaml`, `profiles/<program>_profile.yaml`) or absolute. Empty sends no profiles and the server uses its own defaults. |

The manipulator, frame, and joint names must exist in the loaded URDF and SRDF.
The `monitor_namespace` must identify the environment monitor that should
visualize the resulting trajectory.


## Selecting a planning task

Set `task_name` to one of the Task Composer entries provided by Tesseract:

```yaml
task_name: TrajOptPipeline
```

For this client, prefer an entry ending in `Pipeline`. A pipeline accepts the
structured planning request and performs the required input processing and
formatting before invoking its corresponding task. Entries ending in `Task`
are lower-level building blocks that expect prepared task data.

### General-purpose planners

| Task | Pipeline | Description |
| --- | --- | --- |
| `OMPLTask` | `OMPLPipeline` | Sampling-based motion planning with OMPL. |
| `TrajOptTask` | `TrajOptPipeline` | Trajectory optimization with TrajOpt. |
| `TrajOptIfoptTask` | `TrajOptIfoptPipeline` | Trajectory optimization using the TrajOpt IFOPT implementation. |
| `CartesianTask` | `CartesianPipeline` | Cartesian planning with Descartes followed by TrajOpt refinement. |
| `FreespaceTask` | `FreespacePipeline` | Freespace planning with OMPL followed by TrajOpt refinement. |
| `FreespaceIfoptTask` | `FreespaceIfoptPipeline` | Freespace planning with OMPL followed by TrajOpt IFOPT refinement. |
| `CartesianNPCTask` | `CartesianNPCPipeline` | `CartesianPipeline` without the post-planning contact check. |
| `FreespaceNPCTask` | `FreespaceNPCPipeline` | `FreespacePipeline` without the post-planning contact check. |

The two `NPC` pipelines above are not part of upstream Tesseract. They come from
the `feature/npc-pipelines` branch of `ISW-IPA-Collaboration/tesseract_planning`.

### Descartes planners

`F` uses the single-precision (`float`) Descartes implementation and `D` uses
the double-precision (`double`) implementation. The `NPC` variants omit the
post-planning discrete contact-check stage.

| Task | Pipeline | Description |
| --- | --- | --- |
| `DescartesFTask` | `DescartesFPipeline` | Single-precision Descartes planning with post-planning contact checking. |
| `DescartesDTask` | `DescartesDPipeline` | Double-precision Descartes planning with post-planning contact checking. |
| `DescartesFNPCTask` | `DescartesFNPCPipeline` | Single-precision Descartes planning without the post-planning contact check. |
| `DescartesDNPCTask` | `DescartesDNPCPipeline` | Double-precision Descartes planning without the post-planning contact check. |

### Raster planners

Raster planners use Cartesian planning for the raster segments. Their names
describe how transitions and optional stages are handled:

- `Ft` uses freespace planning for transitions.
- `Ct` uses Cartesian planning for transitions.
- `Only` plans the raster segments and transitions without the surrounding
  freespace approach and departure.
- `Global` adds a global Descartes planning stage before the raster planner.

| Task | Pipeline |
| --- | --- |
| `RasterFtTask` | `RasterFtPipeline` |
| `RasterCtTask` | `RasterCtPipeline` |
| `RasterFtOnlyTask` | `RasterFtOnlyPipeline` |
| `RasterCtOnlyTask` | `RasterCtOnlyPipeline` |
| `RasterFtGlobalTask` | `RasterFtGlobalPipeline` |
| `RasterCtGlobalTask` | `RasterCtGlobalPipeline` |
| `RasterFtOnlyGlobalTask` | `RasterFtOnlyGlobalPipeline` |
| `RasterCtOnlyGlobalTask` | `RasterCtOnlyGlobalPipeline` |
