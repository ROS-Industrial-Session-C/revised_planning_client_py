# Tesseract planning UI

A web page for planning robot motions with Tesseract. You build a program of waypoints, plan it,
look at the result in 3D and tune the planner settings. You can also edit simple scene objects and
run a plan on the robot.

Tesseract does the planning and collision checking. Running a plan goes through `ros2_control`.

![Playing back a plan in the planning UI](images/plan-and-play.gif)

**[UI guide](UI_GUIDE.md):** every part of the page, with pictures.

> **Use it with the mock robot.** It has not been tested on a real robot or with URSim.

## What you need

- Linux with Docker and Docker Compose (tested with Docker Engine 29 and Compose 5.8)
- `vcs` (vcstool)
- An SSH agent with access to the GitHub repositories. The image builds clone over SSH, including
  the repositories in `simple_ur_cell/dependencies.repos`.
- A desktop session. The planning server's compose file needs `DISPLAY` and `XAUTHORITY` to be
  set for every `docker compose` command in `tesseract_docker`, also when you only use the web page.

### Containers

`tesseract_docker/compose.yaml` includes the compose file in each repository's docker folder, so
you start everything from `tesseract_docker`.

| Service | Defined in | What it does |
|---|---|---|
| `planning_web` | this repository, `docker/compose.yaml` | The web page. |
| `trajectory_executor` | this repository, `docker/compose.yaml` | Sends a plan to the active trajectory controller. Execution is off by default. |
| `planning_ui` | this repository, `docker/compose.yaml` | The older Qt window. It has fewer features. |
| `kinematics_service` | `revised_planning_server`, `docker/compose.yaml` | FK, IK, collision and trajectory checks, and profile settings, on a copy of the server's scene. |
| `revised_planning_server`, `trajectory_conversion_service` | `revised_planning_server`, `docker/compose.yaml` | The planning server, and the converter for the Tesseract Workbench. |
| `simple_ur_cell_mock` | `simple_ur_cell`, `docker/docker-compose.yml` | A UR5e cell on mock hardware. The same repository builds the robot description image. |

In `tesseract_docker`, `compose/client.workspace.yaml` also mounts `workspace/` into the client
containers, so they run the code in your workspace. See [the docker folder](../docker/README.md)
for running the client without `tesseract_docker`.

## First-time setup

These steps haven't been tried from a fresh clone.

**1. Get the code.** On this branch, `example_UR.repos` selects the branches the UI needs. Import
the repositories before any `docker compose` command: `compose.yaml` includes files from them.

```bash
git clone -b feature/ui-web-prototype git@github.com:ISW-IPA-Collaboration/tesseract_docker.git
cd tesseract_docker
vcs import workspace/src < example_UR.repos
touch home/.bash_history
```

All commands from here on run in `tesseract_docker`.

**2. Set the terminal variables.** Do this in every new terminal:

```bash
export CURRENT_UID="$(id -u):$(id -g)"
export DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
```

Containers talk to each other on ROS domain 0. If other ROS computers share your network, also
`export ROS_DOMAIN_ID=<number>` with a number they don't use. Set it in the shell, because each
included compose file has its own `.env`.

**3. Build the images.**

```bash
docker compose build tesseract_ros2_moveit
docker compose build revised_planning_server
docker compose build planning_web
docker compose build simple_ur_cell_mock
docker compose --profile descriptions build simple_ur_cell_descriptions
```

The services of one repository share an image: `revised_planning_server` also builds it for the
conversion and kinematics services, and `planning_web` for the other client services.

**4. Build the workspace packages the UI needs.**

```bash
docker compose --profile tools run --rm workspace_builder bash -c '
  source /opt/ros/jazzy/setup.bash &&
  source /opt/tesseract_qt/install/setup.bash &&
  source /opt/tesseract_ros2/install/setup.bash &&
  colcon build --base-paths src --symlink-install \
    --packages-up-to revised_planning_client_py --packages-ignore tesseract_msgs'
```

Don't skip this step. Without it the page runs the code inside the client image, where saving
programs, scenes and profiles doesn't work.

## Start and stop

Start the mock robot, the planning server and the web page:

```bash
docker compose up -d simple_ur_cell_mock revised_planning_server \
  trajectory_conversion_service kinematics_service planning_web trajectory_executor
```

**Name the services.** A plain `docker compose up -d` also starts the real robot driver and other
services that must not run next to the mock.

Then open <http://localhost:8080>. The page takes about 15 seconds to draw the robot.

Check that all six are running:

```bash
docker compose ps
```

### Move the mock to the ready pose

The mock starts with the arm straight up, where TrajOpt often fails. This moves it to a bent pose.
**Send it to the mock only.** Don't run it while a real robot driver is on the same ROS domain.

```bash
docker exec simple_ur_cell_mock bash -c "source /opt/ros/jazzy/setup.bash; ros2 action send_goal /scaled_joint_trajectory_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory '{trajectory: {joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], points: [{positions: [0.0, -1.5708, 1.5708, -1.5708, -1.5708, 0.0], time_from_start: {sec: 2}}]}}'"
```

### Everyday commands

| To | Command |
|---|---|
| Restart the web page (unsaved waypoints and the plan list are lost) | `docker compose up -d --no-deps --force-recreate planning_web` |
| Restart the executor | `docker compose up -d --no-deps --force-recreate trajectory_executor` |
| Follow a log | `docker compose logs -f <service>` |
| Remove only the web page and executor | `docker compose rm -sf planning_web trajectory_executor` |
| Stop and remove everything (added scene objects are lost) | `docker compose down` |

Settings go in front of the command that creates the container, for example
`WEB_PORT=8090 docker compose up -d --no-deps --force-recreate planning_web`.

| Setting | Meaning |
|---|---|
| `WEB_PORT` | Port of the web page (default 8080) |
| `ALLOW_EXECUTION=1` | The executor may move the robot |
| `ROBOT` | Robot file for the executor, from `robots/` (default `ur5e`) |
| `ROS_DOMAIN_ID` | ROS domain (default 0). Export it, so that all containers get the same one. |
| `PROGRAM` | Program the Qt window opens |

To use something else that publishes `/joint_states`, leave `simple_ur_cell_mock` out of the start
command.

After changing the UI's Python code, restart the web page. After changing the executor, restart the
executor, only while the robot is standing still.

### Qt window

The older window also needs RViz for its markers:

```bash
RVIZ_CONFIG_FILE=package://tesseract_planning_kinematics/config/planning_ui.rviz \
  docker compose up -d --no-deps robot_rviz
docker compose up -d --no-deps planning_ui
```

## Your first plan

1. [Move the mock to the ready pose](#move-the-mock-to-the-ready-pose).
2. Click **Program** on the right and open `three_waypoints`.
3. Keep `TrajOptPipeline` selected and press **Plan** in the box at the bottom right.
4. Press **▶ Play** to watch the planned motion.

The panels start closed. Click a name on a side strip to open one. **Guide**, on the left, explains
pipelines, profiles and what you see in 3D.

## What is where

The panels on the right are in the order you use them, from left to right. **Scene** is last.

| Place | What you can do |
|---|---|
| Box at the bottom right | Plan, play back the motion, read the status and reset the view. |
| **Program** panel | Choose the robot group, IK solver and pipeline. Open and save programs, and add waypoints. |
| **Waypoint** panel | Edit the selected waypoint and see how the robot can reach it. |
| **Profile** panel | Change the planner settings, in pipeline order. |
| **Results** panel | Choose and compare earlier plans. **Execute** runs the shown plan on the robot. |
| **Analysis** panel | **Plan check** (Tesseract's trajectory collision check, with each contact in 3D), **Joint plots** (position, velocity and acceleration with limits) and **Task graph** (which pipeline steps ran, how long they took and what failed). |
| **Scene** panel | Add, move and remove boxes, spheres and cylinders. Save or load one object per file in `scenes/`. |

**Scene changes go to the planning server's live scene, for everyone using it.** Editing is off
until you tick **Edit scene**. There is no undo.

## Execute on the mock

```bash
# allow
ALLOW_EXECUTION=1 docker compose up -d --no-deps --force-recreate trajectory_executor
# disallow again
docker compose up -d --no-deps --force-recreate trajectory_executor
```

Restart the executor only while the robot is standing still.

**Execute** asks for confirmation. It works only when the robot is at the plan's start and the scene
has not changed since planning. Plans that can run are marked **can execute**. If the button is
greyed out, the line under it says why.

Before anyone thinks about a real robot:

- **Cancel execution is not an emergency stop.**
- The page has **no login**. Anyone who can open it can change the scene, and can move the robot
  when execution is allowed.
- Between trajectory points the controller follows a curve that **Tesseract has not checked**.
- Check the joint acceleration limits. The UR values look like Tesseract's defaults, not the robot's.
- If the executor crashes or is killed, a running motion carries on.
- The checks for a real UR's state have only been tested in unit tests.
- Only one controller is used at a time. Moving two arms together is not supported.

## Common problems

| Problem | Try this |
|---|---|
| Planning `three_waypoints` fails | [Move the mock to the ready pose](#move-the-mock-to-the-ready-pose) and plan again. It often fails from other poses. |
| **Execute** is greyed out | Read the line under it. Usually execution is off, the robot has moved, or the scene has changed. |
| "The trajectory executor is not running" | `docker compose up -d --no-deps trajectory_executor` |
| No robot on the page, or the status doesn't say *connected* | Run `docker compose down`, then the start command and the ready pose. Restarting only some containers can leave the robot missing. Then check the logs of `simple_ur_cell_mock` and `kinematics_service`. |
| A container name is already in use | A container from an older setup has that name. `docker stop <name> && docker rm <name>`. |
| An added object is hard to find | Added objects are purple. Turn the view; it may be behind part of the cell. |
