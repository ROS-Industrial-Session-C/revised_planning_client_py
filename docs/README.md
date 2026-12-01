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
- An SSH agent with access to the GitHub repositories. The image builds clone over SSH.

### Containers

| Service | Defined in | What it does |
|---|---|---|
| `planning_web` | `tesseract_docker`, `compose.run.yaml` | The web page. Its image is `planning_web.Dockerfile`. |
| `trajectory_executor` | `tesseract_docker`, `compose.run.yaml` | Sends a plan to the active trajectory controller. Execution is off by default. |
| `planning_ui` | `tesseract_docker`, `compose.run.yaml` | The older Qt window. It has fewer features and isn't covered here. |
| `kinematics_service` | `revised_planning_server`, `docker/compose.yaml` | FK, IK, collision and trajectory checks, and profile settings, on a copy of the server's scene. |
| `revised_planning_server`, `trajectory_conversion_service` | `revised_planning_server`, `docker/compose.yaml` | The planning server, and the converter for the Tesseract Workbench. |
| `simple_ur_cell_mock` | `simple_ur_cell`, `docker/docker-compose.yml` | A UR5e cell on mock hardware. The same repository builds the robot description image. |

See each repository for the details.

## First-time setup

These steps were tried from a fresh clone on a computer that had built the images before, so Docker
reused cached layers. They haven't been tried on a computer that is completely new.

**1. Get the code.** On this branch, `example_UR.repos` selects the branches the UI needs:

```bash
git clone -b feature/ui-web-prototype git@github.com:ISW-IPA-Collaboration/tesseract_docker.git
cd tesseract_docker
vcs import workspace/src < example_UR.repos
touch home/.bash_history
```

All commands from here on run in `tesseract_docker`.

**2. Build the images.**

```bash
export CURRENT_UID="$(id -u):$(id -g)" DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
SERVER=workspace/src/planning_playground/revised_planning_server/docker/compose.yaml
ROBOT=workspace/src/descriptions/simple_ur_cell/docker/docker-compose.yml

docker compose build tesseract_ros2_moveit
docker compose -f compose.run.yaml build planning_web
docker compose -f "$SERVER" build
docker compose -f "$ROBOT" --profile descriptions build simple_ur_cell_descriptions
docker compose -f "$ROBOT" build simple_ur_cell_mock
```

**3. Build the workspace packages the UI needs.**

```bash
docker compose --profile tools run --rm workspace_builder bash -c '
  source /opt/ros/jazzy/setup.bash &&
  source /opt/tesseract_qt/install/setup.bash &&
  source /opt/tesseract_ros2/install/setup.bash &&
  colcon build --base-paths src --symlink-install \
    --packages-up-to revised_planning_client_py --packages-ignore tesseract_msgs'
```

## Start and stop

```bash
scripts/planning.sh start
```

Then open <http://localhost:8080>. The page takes about 15 seconds to draw the robot.

| Command | What it does |
|---|---|
| `start` (or `up`) | **Clean start.** Removes the containers below, then starts the mock, server, conversion, kinematics, web page and executor, and moves the mock to the ready pose. Added scene objects are lost. |
| `ready` | Moves the mock to a bent pose that is good to plan from. It does nothing if the mock isn't running or the real driver container is. |
| `web` | Starts or restarts the web page. Unsaved waypoints and the plan list are lost. It starts the executor only if it isn't running. |
| `ui` | Starts or restarts the Qt window and its RViz. Needs a desktop session. |
| `executor` | Starts or restarts the executor. Execution is off unless you set `ALLOW_EXECUTION=1`. |
| `stop web`, `stop ui`, `stop executor` | Stops and removes that part. `stop ui` also removes its RViz. |
| `status` | Lists the containers. |
| `logs <name>` | Follows one log: `mock`, `server`, `conversion`, `kinematics`, `rviz`, `web`, `ui` or `executor`. |
| `down` | Stops and removes all of them. Added scene objects are lost. |
| `help` | Shows the commands. |

Settings go in front of the command, for example `WEB_PORT=8090 scripts/planning.sh web`.

| Setting | Meaning |
|---|---|
| `WEB_PORT` | Port of the web page (default 8080) |
| `ALLOW_EXECUTION=1` | The executor may move the robot |
| `ROBOT` | Robot file for the executor, from `robots/` (default `ur5e`) |
| `MOCK=0` | Don't start the mock; something else publishes `/joint_states` |
| `READY=0` | `start` leaves the mock where it is |
| `ROS_DOMAIN_ID` | ROS domain for all the containers (default 0) |
| `PROGRAM` | Program the Qt window opens |

After changing the UI's Python code, run `scripts/planning.sh web`. After changing the executor, run
`scripts/planning.sh executor`.

## Your first plan

1. Run `scripts/planning.sh ready`.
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
ALLOW_EXECUTION=1 scripts/planning.sh executor    # allow
scripts/planning.sh executor                      # disallow again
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
| Planning `three_waypoints` fails | Run `scripts/planning.sh ready` and plan again. It often fails from other poses. |
| **Execute** is greyed out | Read the line under it. Usually execution is off, the robot has moved, or the scene has changed. |
| "The trajectory executor is not running" | `scripts/planning.sh executor` |
| No robot on the page, or the status doesn't say *connected* | `scripts/planning.sh start`. Then check `logs mock` and `logs kinematics`. |
| An added object is hard to find | Added objects are purple. Turn the view; it may be behind part of the cell. |
