"""The pages of the guide panel. Background: tesseract-guide.md."""

from typing import Tuple

INTRO = """**Plan a motion for the robot, check it, tune it.**

**Only Execute moves the robot**, after a confirmation, and only when the trajectory executor was
started with execution enabled. Planning and previews move nothing."""

FIRST_PLAN = """1. **Check the Status line** in the box at the bottom right: it should say *connected*.
   Click a name on a side strip to open that panel.
2. **Add a waypoint** (*Program* panel, under *Waypoints*), or open a saved program under
   *Open a program*.
   - **+ Cartesian waypoint:** a tool pose. It starts where the tool is now. Drag the arrows or rings
     in the 3D view, or type a position in the *Waypoint* panel and press **Apply pose**.
   - **+ Joint waypoint:** six joint angles, from the arm now or from a named pose. Change them with
     the sliders (*Waypoint* panel) and press **Apply joints**.
3. **Check the green see-through robot.** For a Cartesian waypoint it is a *guess*: *What the robot
   does here* lists the other ways to reach the pose. **Pin** one to require it.
4. **Pick a pipeline** under *Robot and planner*. Start with `TrajOptPipeline`.
5. In the box at the bottom right, press **Plan**. The plan starts from where the arm is now.
6. Press **▶ Play** and watch the blue see-through robot. In the *Results* panel, choose earlier plans in the **Plan**
   list or step with **‹ Older** and **Newer ›**.
   **Execute** runs the shown plan on the robot. The line under it says why it is disabled; plans
   marked **can execute** start where the robot is now. *Cancel execution* is not an emergency stop.
7. **Save** the program under *Waypoints* to run it later with the command-line client."""

SCENE = """| In the 3D view | Meaning |
|---|---|
| Solid robot | The arm now |
| Green ghost | The selected waypoint, before planning |
| Red ghost | That pose collides |
| Blue ghost | The planned motion. Over a green one it looks blue-green: they agree |
| Yellow ball | Selected waypoint |
| Blue / grey ball | Cartesian / joint waypoint (click to select) |
| Blue line | Tool positions along the shown plan, joined by straight lines |
| Orange line | The same for the plan you compare it with (*What was different*) |

Drag with the mouse to turn the view, right-drag to move it, scroll to zoom. **Reset view** brings
back the starting viewpoint."""

PROFILES = """A **profile** is a named set of planner settings. Each waypoint (move) and the program have a
profile name, and every task of the pipeline looks up those two names.

- **Move profile:** found by the **waypoint's** profile name.
- **Composite, solver, MinLengthTask and contact check profiles:** found by the **program's** name.
- A name with no entry gets Tesseract's built-in defaults, **not** your `DEFAULT` entry.
- OMPL keeps its collision settings in its move profile, TrajOpt in its composite profile.

The **Profile** panel follows the pipeline: one folder per task, in the order the tasks run, with
the move profile first and then the program profile. **(14 set)** in a folder's title: the chosen
names set 14 options there; the rest are Tesseract defaults.

1. Choose a waypoint, its **move profile** and the **program profile**.
2. Change a value in a task's folder. It applies at once. If the server refuses it, nothing changes.
3. `DEFAULT` and named profiles stay as they are: your change goes to a new name (`CUSTOM_1`, …).
   A move profile change is for the chosen waypoint only.
4. To keep the settings, type a name and press **Save move profile** (every waypoint gets it) or
   **Save program profile**.
5. **Plan** again and compare the plans.

Every option is shown. `●` marks one written in the profile; the others show what the server uses.
To unset one, choose **default:** in its list, or empty its box. A greyed option has no effect now;
hover over it to see why.

**pair_margins** is a table of link pairs. To add or change a pair, choose **first_link** and
**second_link** (its margins appear), type the margins and press **Set pair margin**. **Remove
pair** takes it out. `every moving link` as second_link does this for one obstacle and all of the arm.

Edits are lost when the page restarts unless you **Save profiles file**; then **save the program** too,
which holds the profile names."""

FAILURES = """| You see | Likely cause | Try |
|---|---|---|
| `OPT_PENALTY_ITERATION_LIMIT` | TrajOpt could not meet all its limits | Start from a bent arm pose (not straight up); check the waypoint's ghost; Pin a solution; or use `FreespacePipeline` |
| `DiscreteContactCheckTask: Contact(s) found` | The finished path touches something; the message names the two parts | Move the waypoint, raise the collision margin in the profile, or change pipeline. With OMPL, plan again |
| *No IK solution* | The pose is out of reach | Move the waypoint closer |
| *Every IK solution collides* | The tool pose puts the arm into something | Move or turn the waypoint |
| *undefined profile(s)* | A waypoint names a profile the file does not have | Pick another profile, or create a profile with that name in the Profile panel |
| *no joint state yet* | The robot (or mock) is not publishing | Start it |"""

WORDS = """| Word | Meaning |
|---|---|
| Waypoint | One target of the motion |
| Move type | `FREESPACE`: any collision-free way. `LINEAR`: the tool goes in a straight line |
| IK (inverse kinematics) | Finding joint angles that put the tool at a pose. Usually there are several answers |
| Configuration | One of those answers: for example elbow up or elbow down |
| Pin | Turn a Cartesian waypoint into the joint angles you chose |
| Profile / pipeline | How to plan / which steps run (see above) |"""

# (title, text)
SECTIONS: Tuple[Tuple[str, str], ...] = (
    ('Your first plan', FIRST_PLAN),
    ('What you see in 3D', SCENE),
    ('Profiles in short', PROFILES),
    ('When planning fails', FAILURES),
    ('Words used here', WORDS),
)
