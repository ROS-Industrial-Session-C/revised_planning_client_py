# Tesseract planning UI

A web page for planning robot motions with Tesseract. You build a program of waypoints, plan it,
look at the result in 3D and tune the planner settings. You can also edit simple scene objects, run a
plan on the robot and publish a plan to a ROS 2 topic.

Tesseract does the planning and collision checking. Running a plan goes through `ros2_control`.

![Playing back a plan in the planning UI](images/plan-and-play.gif)

**[UI guide](UI_GUIDE.md):** a tour of the page, with pictures.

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
| `robot_rviz` | `revised_planning_server`, `docker/compose.yaml` | Optional: [RViz](#rviz-optional) with the Tesseract Workbench. |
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
touch home/.bash_history   # see the note below
```

`home/.bash_history` keeps the shell history of the development containers in
`tesseract_docker/compose.run.yaml`, such as `tesseract_ros2_moveit`. It is not in git. If it is
missing when one of them starts, Docker creates a **folder** of that name, owned by root: the history
is not saved, and `touch` then fails with "Permission denied". `sudo rmdir home/.bash_history`
removes such a folder. The services in this README do not mount the file, so they work without it.

All commands from here on run in `tesseract_docker`.

**2. Set the terminal variables.** Do this in every new terminal:

```bash
export CURRENT_UID="$(id -u):$(id -g)"
export DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-$HOME/.Xauthority}"
```

Containers talk to each other on ROS domain 0. If other ROS computers share your network, also
`export ROS_DOMAIN_ID=<number>` with a number they don't use. Set it in the shell, because each
included compose file has its own `.env`.

**3. Build the images.** Run the command for what this computer is for.

**Full:** everything on one computer.

```bash
docker compose --profile descriptions build tesseract_ros2_moveit revised_planning_server \
  planning_web simple_ur_cell_mock simple_ur_cell_descriptions
```

**Server:** the planning server, for clients on other computers.

```bash
docker compose --profile descriptions build revised_planning_server simple_ur_cell_descriptions
```

**Client:** the web page and the executor, using a server on another computer.

```bash
docker compose --profile descriptions build tesseract_ros2_moveit planning_web \
  simple_ur_cell_descriptions
```

- If the mock runs on a server or client computer, also build `simple_ur_cell_mock` there.
- For RViz on a client computer, also build `revised_planning_server` there.
- The server and the client need the same robot descriptions.

The services of one repository share an image: `revised_planning_server` also builds it for the
conversion, kinematics and RViz services, and `planning_web` for the other client services.

**4. Build the workspace packages the UI needs** (full and client setups).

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

Run the command for your setup.

**Full:** the mock robot, the planning server and the web page.

```bash
docker compose up -d simple_ur_cell_mock revised_planning_server \
  trajectory_conversion_service kinematics_service planning_web trajectory_executor
```

**Server:** add `simple_ur_cell_mock` if the mock runs on this computer.

```bash
docker compose up -d revised_planning_server trajectory_conversion_service kinematics_service
```

**Client:**

```bash
docker compose up -d planning_web trajectory_executor
```

**Server and client on two computers has not been tested.** Do steps 1 and 2 on both, because
`compose.yaml` needs every repository. Use the same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`, on a
network that lets ROS 2 discovery through. Run the mock on one of them only.

**Name the services.** A plain `docker compose up -d` also starts the real robot driver and other
services that must not run next to the mock.

Then open <http://localhost:8080> on the computer that runs the web page. The page takes about 15
seconds to draw the robot.

Check that the services you started are running (six in the full setup):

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

### RViz (optional)

You can use the web page, RViz, or both. RViz shows the planning server's scene (the robot and the
obstacles) and receives plans in its **Tesseract Workbench** panel. You cannot edit the web page's
waypoints in RViz.

| You want | Start |
|---|---|
| Web page only | The command under [Start and stop](#start-and-stop) |
| Web page and RViz | The same command, then `robot_rviz` |
| RViz only | The mock, `revised_planning_server`, `trajectory_conversion_service` and `robot_rviz`. Plan with the command-line client. |

Start RViz in a terminal on the computer's desktop, with the variables from step 2:

```bash
docker compose up -d --no-deps robot_rviz
```

It does not start the planning server. For a plan to appear, `revised_planning_server` and
`trajectory_conversion_service` must be running. A plan made on the web page then appears in RViz,
and the status line says **shown in the Workbench**.

For RViz without the web page:

```bash
docker compose up -d simple_ur_cell_mock revised_planning_server trajectory_conversion_service
docker compose up -d --no-deps robot_rviz
# plan once; the plan appears in the Workbench
docker compose run --rm --no-deps revised_planning_client_py
```

| To | Command |
|---|---|
| See why the window does not open | `docker compose logs -f robot_rviz` |
| Close RViz and remove its container | `docker compose rm -sf robot_rviz` |

RViz needs `DISPLAY`, `XAUTHORITY` and the graphics device `/dev/dri`. If it is refused access to the
graphics device, run `getent group video render` and set `VIDEO_GID` and `RENDER_GID` to the group
numbers it prints (defaults 44 and 992).

### Qt window

The older window also needs RViz, with another configuration that shows its waypoint markers. This
recreates `robot_rviz` if it is already running:

```bash
RVIZ_CONFIG_FILE=package://tesseract_planning_kinematics/config/planning_ui.rviz \
  docker compose up -d --no-deps robot_rviz
docker compose up -d --no-deps planning_ui
```

## Your first plan

1. [Move the mock to the ready pose](#move-the-mock-to-the-ready-pose).
2. In the **Program** panel, which is open when the page loads, open `three_waypoints`.
3. Keep `TrajOptPipeline` selected and press **Plan** in the box at the bottom right.
4. Press **▶ Play** to watch the planned motion.

The other side panels start closed. Click a name on a side strip to open one. **Guide**, on the left,
explains pipelines, profiles, planner settings and what you see in 3D. If a plan fails, paste the
error message into the guide's **Search** box.

## What is where

The panels on the right are in the order you use them, from left to right. **Scene** is last. When
the page loads, **Program** is open, and the other panels and the two bars are closed.

| Place | What you can do |
|---|---|
| **Guide** panel, on the left | Read how the page and planning work, and what each failure message means. **Search** looks through the whole guide. |
| Box at the bottom right | Plan, play back the motion, set the playback options, read the status and reset the camera view. |
| **Program** panel | Choose the robot group, IK solver and pipeline. Open and save programs. Add and edit waypoints, and see the inverse kinematic solutions of the selected one. |
| **Profile** panel | Change the planner settings, in pipeline order. Coloured headers tell move profiles and composite profiles apart. |
| **Results** panel | Choose earlier plans, compare them and see the settings that were sent. |
| **Plan Result Analysis** panel | **Plan check** (Tesseract's trajectory collision check, with each contact in 3D), **Joint plots** (position, velocity and acceleration with limits) and **Task graph** (which pipeline steps ran, how long they took and what failed). |
| **Execute** bar, at the top | Run the shown plan on the robot. |
| **Publish Plan** bar, below it | Publish the shown plan on a ROS 2 topic as a `trajectory_msgs/msg/JointTrajectory`. See the [UI guide](UI_GUIDE.md#publish-a-plan-to-a-topic). |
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

Open the **Execute** bar at the top of the page. **Execute** asks for confirmation. It works only
when the robot is at the plan's start and the scene has not changed since planning. Plans that can
run are marked **can execute** in the **Plan** list of **Results**. If the button is greyed out, the
line under it says why. While a motion runs, the bar opens by itself and shows **Cancel execution**.

Before anyone thinks about a real robot:

- **Cancel execution is not an emergency stop.**
- The page has **no login**. Anyone who can open it can change the scene, can move the robot when
  execution is allowed, and can publish a plan. **Publish Plan** does not depend on that setting: a
  receiver of the topic may move a robot.
- Between trajectory points the controller follows a curve that **Tesseract has not checked**.
- Check the joint acceleration limits. The UR values look like Tesseract's defaults, not the robot's.
- If the executor crashes or is killed, a running motion carries on.
- The checks for a real UR's state have only been tested in unit tests.
- Only one controller is used at a time. Moving two arms together is not supported.

## Common problems

| Problem | Try this |
|---|---|
| Planning `three_waypoints` fails | [Move the mock to the ready pose](#move-the-mock-to-the-ready-pose) and plan again. It often fails from other poses. |
| A plan fails with another message | Paste it into **Search** in the **Guide** panel. The guide explains the common failure messages and suggests fixes. |
| **Execute** is greyed out | Open the **Execute** bar and read the line under the button. Usually execution is off, the robot has moved, or the scene has changed. |
| **Publish Plan** is greyed out | Read the line under the button. Usually no topic is chosen or the topic has no subscriber. |
| "The trajectory executor is not running" | `docker compose up -d --no-deps trajectory_executor` |
| No robot on the page, or the status doesn't say *connected* | Run `docker compose down`, then the start command and the ready pose. Restarting only some containers can leave the robot missing. Then check the logs of `simple_ur_cell_mock` and `kinematics_service`. |
| A container name is already in use | A container from an older setup has that name. `docker stop <name> && docker rm <name>`. |
| An added object is hard to find | Added objects are purple. Turn the view; it may be behind part of the cell. |
