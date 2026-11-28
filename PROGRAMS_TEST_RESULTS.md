# Test results

Results of running the programs in this directory. Each section is one program. Counts are
successful runs out of runs; the scene had no obstacle box unless stated. Robot: `ur_arm` with the
EGP64 gripper, table top at z = 0 in `base_link`.

**These results are from the old robot model.** The descriptions image now has an EGU 50 on a tool
changer, which reaches about 8 to 9 cm lower. At z = 0.25 the `three_waypoints` poses now put the
jaws inside the table. See "EGU 50 retest" at the end of this file.

## three_waypoints

Three Cartesian waypoints, tool pointing down, all at the same height z, FREESPACE moves:
(-0.2, 0.7, z), (-0.2, 0.4, z), (0.0, 0.4, z). The client prepends the start move from `/joint_states`.
At z = 0.3 the fingertips are about 11 cm above the table.

| Pipeline | Profile | z (m) | Result | Failure |
| --- | --- | --- | --- | --- |
| `OMPLPipeline` | `DEFAULT`, no collision margin | 0.3, 0.25 | about 2/16 | `DiscreteContactCheckTask`: contacts of 0.7 to 18 mm, varying between finger–table, `egp64_base_link`–table, `egp64_base_link`–forearm and finger–upper_arm |
| `OMPLPipeline` | `DEFAULT` plus 5 cm table pair margins on the gripper | 0.3 | no improvement | same contact check failure |
| `OMPLPipeline` | pair margin of 0.11 m or more on the fingers | 0.3 | 0 | OMPL rejects the goals as invalid |
| `OMPLPipeline` | `default_margin: 0.02` on all pairs | 0.3 | 0 | OMPL rejects the goals (arm self-pairs count as collisions) |
| `FreespacePipeline` | `FREESPACE_TABLE`: collision cost 4 cm and constraint 2 cm | 0.3 | 0/8 | `TrajOptMotionPlannerTask`: `OPT_PENALTY_ITERATION_LIMIT` (5), `OPT_FAILED` (2), `OPT_SCO_ITERATION_LIMIT` (1) |
| `FreespacePipeline` | `FREESPACE_TABLE` with the constraint off, cost 4 cm | 0.3 | 1/8 | contact check: 0.5 to 17.6 mm, table with gripper base, finger or forearm, and finger with upper arm |
| `FreespacePipeline` | `FREESPACE_TABLE` with cost 2 cm and constraint 1 cm | 0.3 | 0/8 | `TrajOptMotionPlannerTask`: `OPT_PENALTY_ITERATION_LIMIT` (5), `OPT_FAILED` (3) |
| `TrajOptPipeline` | `FREESPACE_TABLE` | 0.3 | 8/8 | none |
| `TrajOptPipeline` | `FREESPACE_TABLE` | 0.25 | 8/8 | none |
| `TrajOptPipeline` | `DEFAULT` | 0.3 | 8/8 | none |
| `TrajOptPipeline` | `DEFAULT` | 0.25 | 0/8 | `DiscreteContactCheckTask`: `egp64_right_finger`–table at step 7, about 0.0 m, identical in all 8 runs |

The `TrajOptPipeline` rows are 8 runs each on the live stack (`ROS_DOMAIN_ID=0`). TrajOpt starts from a
straight joint-space seed, so its result is repeatable.

### Findings

* Every `OMPLPipeline` failure is in the final contact check (margin 0): a few millimetres of contact.
  Pair margins in OMPL do not remove it.
* Adding TrajOpt after OMPL (`FreespacePipeline`) did not fix it. With the collision constraint on,
  TrajOpt fails to converge; with it off, the contact check fails as with OMPL alone.
* `TrajOptPipeline` alone does work. `FREESPACE_TABLE` matters at z = 0.25 and not at 0.3. Why it works
  where `FreespacePipeline` does not is not established.
* The cause of the OMPL and `FreespacePipeline` contacts is not established. An unproven suspicion: the
  gripper joint `egp64_joint` is not in the `ur_arm` group, so the planners and the final check may
  treat it differently.

### Descartes

| Pipeline | Profile | z (m) | Result |
| --- | --- | --- | --- |
| `DescartesFPipeline` | `DEFAULT` | 0.25 | 3/3: 13 trajectory states, 5.787 s, identical in each run |

Not tested: a run with the obstacle box.

## constraint_ee_down

Six Cartesian waypoints along y at x = 0.35, z = 0.40, tool pointing down (profile `EE_DOWN`,
`MinLengthTask` `min_length: 100`). Move 1 is `FREESPACE`, moves 2 to 6 are `LINEAR`. Every waypoint
carries tolerances (dx, dy, dz, roll, pitch, yaw), read by TrajOpt with `use_tolerance_override: false`.
Runs are on the live stack, one run per row unless a count is given, with `TrajOptPipeline`.

| Tolerances on every waypoint | Change | Result | Failure |
| --- | --- | --- | --- |
| dx, dy, dz, roll, pitch = 0; yaw ±0.2 | none | fails | `TrajOptMotionPlannerTask`: `OPT_PENALTY_ITERATION_LIMIT` |
| position 0.0001 to 0.001 m, tilt 0 to 0.01 rad; yaw ±0.2 | none | fails | same |
| position 0.01 m, tilt 0.1 rad; yaw ±0.2 | none | fails | same |
| position 0.05 m, tilt 0.5 rad; yaw ±0.2 | none | fails | same |
| position and tilt 0; yaw ±1.0 | none | fails | same |
| position and tilt 0; yaw ±2.0 | none | fails | same |
| position and tilt 0; yaw ±2.4, ±2.6, ±2.8, ±π | none | succeeds | none |
| all tolerances 0, yaw free through `coeff` | `cartesian_constraint_config.coeff: [5, 5, 5, 5, 5, 0]` | 3/3 planned | none; joint jumps at waypoints 3 and 4 remain (seen in RViz) |

### Findings

* The yaw band decides whether TrajOpt converges, not the position or tilt tolerances: 5 cm and 0.5 rad
  of slack fail with yaw ±0.2, while zero position and tilt succeed once the yaw band is about ±2.4 or
  wider (the threshold lies between 2.0 and 2.4). Why is not established.
* A zero `coeff` on the yaw plans as reliably as the wide band but does not remove the joint jumps;
  that change to `EE_DOWN` was reverted.
* With `min_length: 100` the tool stays down, but the joints change quickly at waypoints 3 and 4
  (steps 51 to 52 and 68 to 69, 17 steps per segment). The cause is not established.
* Not tried: stronger smoothing in the composite profile (`velocity_coeff`, `acceleration_coeff`,
  `smooth_jerks`).

### Descartes

| Pipeline | Profile | Result |
| --- | --- | --- |
| `DescartesFPipeline` | `EE_DOWN` (yaw sampled every 20 degrees, tolerances on the waypoints not read) | 3/3: 103 trajectory states, 6.912 s, identical in each run |

Joint values along the path were not checked. Not tested: a run with the obstacle box.

## collision and collision_waypoints

Start pose (0.393, 0.233, 0.488), tool turned down in place, then FREESPACE to (0.4, -0.2, 0.45); the
straight path crosses the box `obstacle` of `scenes/collision_scene.yaml` (added by hand; the live scene was
not read back). `collision_waypoints` is the same path split into ten Cartesian waypoints. One run each,
on the live stack (`ROS_DOMAIN_ID=0`). Margins are pair margins between the box and the arm and gripper links.

| Pipeline | Program | Profile | Result | Failure |
| --- | --- | --- | --- | --- |
| `CartesianPipeline` | `collision` | `SMALL_MARGIN`: TrajOpt 1 cm, weight 1, default seed length | fails | `DiscreteContactCheckTask`: step 6.8, `egp64_left_finger`, -3.6 mm |
| `CartesianPipeline` | `collision` | `SMALL_MARGIN`: TrajOpt 1 cm, weight 20, `min_length: 20` | succeeds, 21 states | none |
| `DescartesFPipeline` | `collision` | `SMALL_MARGIN`: Descartes vertex margin 1 cm | fails | `DiscreteContactCheckTask`: step 13.0, `egp64_base_link`, -4.1 mm |
| `DescartesFPipeline` | `collision` | as above, vertex margin 5 cm | fails | identical: step 13.0, `egp64_base_link`, -4.1 mm |
| `DescartesFPipeline` | `collision_waypoints` | vertex margin 5 cm | fails | `DescartesMotionPlannerTask`: Failed to build graph |
| `DescartesFPipeline` | `collision_waypoints` | `enable_collision: false` only | fails | exception: collision checker must not be a nullptr if collisions are not allowed |
| `DescartesFPipeline` | `collision_waypoints` | `enable_collision: false`, `allow_collision: true` | fails | `DiscreteContactCheckTask`: step 7.3, `egp64_base_link`, -3.6 mm |

### Findings

* The planning task has to be stricter than `DiscreteContactCheckTask`, and TrajOpt needs enough
  states and a strong enough collision weight. With the default seed length and weight 1, TrajOpt left a
  3.6 mm penetration between two of its states that the final check found. `min_length: 20` and weight 20
  fixed it.
* `DescartesFPipeline` cannot avoid the box on this path. With one Cartesian target the margin changed
  nothing (the same contact at the same step), so the states between the two Cartesian poses were not
  checked by Descartes. With a Cartesian waypoint every ~5 cm it fails to build the graph; with its
  collision check switched off the graph builds and the final check reports the box. So the box is why
  the graph fails.
* The colliding link is `egp64_base_link`, part of the gripper. Its pose follows the tool pose, so no IK
  choice moves it clear; this is the likely reason Descartes cannot help. Not verified by looking at
  the individual IK solutions.
* `CartesianPipeline` works because TrajOpt moves the tool off the line after Descartes.
* The `debug: true` field of the Descartes move profile printed nothing in the server log.
* `enable_collision: false` needs `allow_collision: true`; either alone is rejected.
* Not tested: `TrajOptPipeline` and `FreespacePipeline` on this program, the other variants
  (`SAFE_MARGIN`, `CONTINUOUS`, `COST*`), repeated runs.

## EGU 50 retest (2026-11-28)

Server: `revised_planning_server` (`yasmine_drafts`) with `simple_ur_cell_descriptions:jazzy`,
`use_tool_changer:=true`, on a private `ROS_DOMAIN_ID`, no added scene objects. The start pose was a
fixed `/joint_states` publisher, not a controller; nothing was executed.

Poses: **straight-up** = (pan, lift, elbow, w1, w2, w3) = (0, -1.57, 0, -1.57, 0, 0), what the running
mock reported (singular). **ready** = (0, -1.5708, 1.5708, -1.5708, -1.5708, 0). **end** = where
`three_waypoints` finishes, (-1.231, -1.349, -2.124, -1.240, 1.571, -2.802).

### Why z = 0.25 stopped working

With the tool down the EGU 50 jaws reach about 0.277 m below `tool0`. At z = 0.25 none of the IK
solutions of the three waypoints is collision-free (0/4, 0/8, 0/8: jaws in the table). The first
collision-free height tried was 0.28 (3 mm clearance). The program now uses z = 0.35.

### Comparison at z = 0.35, `FREESPACE_TABLE`, 8 runs each (successes)

| Start | Profile | `TrajOptPipeline` | `FreespacePipeline` | `OMPLPipeline` |
| --- | --- | --- | --- | --- |
| ready | old `egp64` link names | 8 | 1 | 3 |
| ready | `egu50` link names | 8 | 2 | 2 |
| ready | no profile file | 8 | 1 | 3 |
| straight-up | old `egp64` link names | 0 | 1 | 2 |
| straight-up | `egu50` link names | 0 | 2 | 3 |
| straight-up | no profile file | 0 | 1 | 3 |

`TrajOptPipeline` also failed 0/8 from **end**, and 0/8 from straight-up with a joint move to the
ready pose added as the first move of the program. `OMPLPipeline` failures were contacts found by the
final contact check; `FreespacePipeline` failed in that check or TrajOpt did not converge. The causes
were not investigated further.

### Final setup (the committed configs, no overrides)

| Plan | Start | Result |
| --- | --- | --- |
| `go_ready.yaml` | straight-up | 20/20 |
| `go_ready.yaml` | end | 20/20 |
| `revised_planning_client.yaml` (`three_waypoints`) | ready | 30/30 |

`go_ready` also planned 8/8 from straight-up with `FreespacePipeline` and `OMPLPipeline`.

One planned trajectory of each was checked with Tesseract's discrete contact checker, 50 joint-space
steps between states: no contact. Leaving out the fixed `base_link_inertia`/`upper_arm_link` gap
(17 mm), the nearest pairs were:

| Trajectory | Nearest pair |
| --- | --- |
| `three_waypoints`, `egu50` link names | `egu50_jaw_left`/`table` 40 mm |
| `three_waypoints`, old `egp64` link names | `egu50_jaw_left`/`table` under 0.5 mm |
| `go_ready` (both starts) | `camera_2`/`wrist_1_link` 63 mm |

So a successful plan does not by itself mean there is clearance: with the old names the 4 cm table
margin did not apply to the gripper. The free-space moves dip between the waypoints (`tool0` down to
z = 0.287 in the old-names path).

Not retested with the EGU 50: `constraint_ee_down`, `collision`, `whiteboard_write`, the demo configs,
the dual FR3 configs and `pick_and_place` (which still uses the `egp64_tcp` frame).
