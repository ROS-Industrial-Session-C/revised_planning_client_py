"""The pages of the guide panel. Background: tesseract-guide.md."""

from typing import Tuple

INTRO = """**Plan a motion for the robot, check it, tune it.**

**Nothing on this page moves the robot.** Each plan is published for the Tesseract Workbench. If a
trajectory executor is running, it keeps the latest plan and moves only when its *execute* service
is called."""

FIRST_PLAN = """1. **Check the Status line** at the top of the panel: it should say *connected*.
2. **Add a waypoint** (*Program* tab), or open a saved program under *Open a program*.
   - **+ Cartesian waypoint:** a tool pose. It starts where the tool is now. Drag the arrows or rings
     in the 3D view, or type a position and press **Apply pose**.
   - **+ Joint waypoint:** six joint angles, from the arm now or from a named pose. Change them with
     the sliders and press **Apply joints**.
3. **Check the green see-through robot.** For a Cartesian waypoint it is a *guess*: *What the robot
   does here* lists the other ways to reach the pose. **Pin** one to require it.
4. **Pick a pipeline** under *Robot and planner*. Start with `TrajOptPipeline`.
5. Under *Plan and preview*, press **Plan**. The plan starts from where the arm is now.
6. Press **▶ Play** and watch the blue see-through robot. Choose earlier plans in the **Plan** list
   or step with **‹ Older** and **Newer ›**.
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

Drag with the mouse to turn the view, right-drag to move it, scroll to zoom. **Reset camera** brings
back the starting viewpoint."""

PIPELINES = """A **pipeline** is the chain of steps that turns waypoints into a timed trajectory.
Most end with a collision check, so you get a checked trajectory or an error.

| Pipeline | Use it when | Watch out |
|---|---|---|
| `TrajOptPipeline` | The way is fairly clear and you want a smooth, repeatable motion | Only improves a first straight guess: it can fail to get round obstacles |
| `FreespacePipeline` | You need a way round obstacles, then smoothing (the general-purpose choice) | The path search is random |
| `OMPLPipeline` | You want to see the path search alone | Random, not smoothed: expect detours |
| `CartesianPipeline` | Tool paths and straight-line moves | |
| `Descartes…` | The exact poses matter, not the motion between them | `NPC` types skip the collision check |

`…Ifopt…` types use another version of TrajOpt with its own settings. *What the chosen pipeline does
here*, under a selected waypoint, says what it does with Cartesian waypoints."""

PROFILES = """A **profile** is a named set of planner settings. Waypoints and the program each carry a
profile name.

- Settings about **one waypoint** are found by the **waypoint's** name.
- **Collision, smoothing, optimiser and final check** are found by the **program's** name. Changing
  a waypoint's profile does not change these.
- A name with no settings gets Tesseract's built-in defaults, **not** your `DEFAULT` entry.

To tune: open the **Profiles** tab, choose a waypoint and a group of settings, change values,
**Apply changes**, then **Plan** again and compare the two plans. Edits are lost when the page's
program restarts unless you **Save profiles**."""

FAILURES = """| You see | Likely cause | Try |
|---|---|---|
| `OPT_PENALTY_ITERATION_LIMIT` | TrajOpt could not meet all its limits | Start from a bent arm pose (not straight up); check the waypoint's ghost; Pin a solution; or use `FreespacePipeline` |
| `DiscreteContactCheckTask: Contact(s) found` | The finished path touches something; the message names the two parts | Move the waypoint, raise the collision margin in the profile, or change pipeline. With OMPL, plan again |
| *No IK solution* | The pose is out of reach | Move the waypoint closer |
| *Every IK solution collides* | The tool pose puts the arm into something | Move or turn the waypoint |
| *undefined profile(s)* | A waypoint names a profile the file does not have | Pick another profile, or create it in the Profiles tab |
| *no joint state yet* | The robot (or mock) is not publishing | Start it |"""

WORDS = """| Word | Meaning |
|---|---|
| Waypoint | One target of the motion |
| Move type | `FREESPACE`: any collision-free way. `LINEAR`: the tool goes in a straight line |
| IK (inverse kinematics) | Finding joint angles that put the tool at a pose. Usually there are several answers |
| Configuration | One of those answers: for example elbow up or elbow down |
| Pin | Turn a Cartesian waypoint into the joint angles you chose |
| Profile / pipeline | How to plan / which steps run (see above) |"""

# (title, text, open at first)
SECTIONS: Tuple[Tuple[str, str, bool], ...] = (
    ('Your first plan', FIRST_PLAN, True),
    ('What you see in 3D', SCENE, False),
    ('Which pipeline?', PIPELINES, False),
    ('Profiles in short', PROFILES, False),
    ('When planning fails', FAILURES, False),
    ('Words used here', WORDS, False),
)
