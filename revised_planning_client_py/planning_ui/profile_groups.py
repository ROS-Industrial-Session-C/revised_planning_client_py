"""Which profile settings a pipeline reads, and under which name. No ROS.

From the Tesseract 0.35 sources (task_composer_plugins.yaml and the ``getProfile`` calls):

* A task looks settings up by (task, profile type, name). The name is the **move's** profile for
  per-waypoint settings and the **program's** profile for everything else.
* A name without an entry gets Tesseract's built-in defaults. It does not fall back to the
  ``DEFAULT`` entry of a profiles file; that entry applies to the name ``DEFAULT`` only.
* No typed pipeline runs the Simple planner as a step (MinLength uses its own settings of it), so
  the ``simple_*`` types are not listed.
"""

from dataclasses import dataclass
from typing import Tuple

MOVE = 'move'        # looked up by the profile of each move
PROGRAM = 'program'  # looked up by the profile of the program


@dataclass(frozen=True)
class Group:
    namespace: str     # the task that reads it
    profile_type: str  # the ProfilePoly field
    scope: str         # MOVE or PROGRAM
    title: str
    about: str


def _ompl() -> Tuple[Group, ...]:
    return (Group('OMPLMotionPlannerTask', 'ompl_real_vector_move', MOVE, 'OMPL: search to this waypoint',
                  'Planning time, planners and the collision check while searching for the path that '
                  'ends at this waypoint.'),)


def _trajopt() -> Tuple[Group, ...]:
    namespace = 'TrajOptMotionPlannerTask'
    return (
        Group(namespace, 'trajopt_default_move', MOVE, 'TrajOpt: how to reach this waypoint',
              'Whether the waypoint is a hard constraint or a cost, its tolerances and weights.'),
        Group(namespace, 'trajopt_default_composite', PROGRAM, 'TrajOpt: collision and smoothing',
              'Collision avoidance (cost and constraint, margins) and smoothing of the whole path.'),
        Group(namespace, 'trajopt_osqp_solver', PROGRAM, 'TrajOpt: optimiser',
              'Iteration limits and tolerances of the optimiser and its QP solver.'),
    )


def _trajopt_ifopt() -> Tuple[Group, ...]:
    namespace = 'TrajOptIfoptMotionPlannerTask'
    return (
        Group(namespace, 'trajopt_ifopt_default_move', MOVE, 'TrajOpt IFOPT: how to reach this waypoint',
              'Whether the waypoint is a hard constraint or a cost, its tolerances and weights.'),
        Group(namespace, 'trajopt_ifopt_default_composite', PROGRAM, 'TrajOpt IFOPT: collision and smoothing',
              'Collision avoidance and smoothing of the whole path.'),
        Group(namespace, 'trajopt_ifopt_osqp_solver', PROGRAM, 'TrajOpt IFOPT: optimiser',
              'Iteration limits and tolerances of the optimiser and its QP solver.'),
    )


def _descartes(precision: str) -> Tuple[Group, ...]:
    namespace = 'DescartesMotionPlannerTask'
    return (
        Group(namespace, f'descartes_default_move_{precision}', MOVE, 'Descartes: candidates at this waypoint',
              'Sampling about the tool axis, IK solver and collision check of the candidate poses.'),
        Group(namespace, f'descartes_ladder_graph_solver_{precision}', PROGRAM, 'Descartes: graph search',
              'The search for the cheapest path through the candidates.'),
    )


_MIN_LENGTH = Group('MinLengthTask', 'min_length', PROGRAM, 'Before planning: minimum number of states',
                    'Adds states between the waypoints until the program has this many.')
_CONTACT_CHECK = Group('DiscreteContactCheckTask', 'contact_check', PROGRAM, 'After planning: contact check',
                       'The final collision check of the finished path. It decides whether the plan is '
                       'accepted.')
_TIMING = (
    Group('IterativeSplineParameterizationTask', 'iterative_spline_composite', PROGRAM,
          'Timing: speed of the whole path', 'Velocity and acceleration scaling of the finished trajectory.'),
    Group('IterativeSplineParameterizationTask', 'iterative_spline_move', MOVE,
          'Timing: speed to this waypoint', 'Overrides the scaling of the whole path for this waypoint.'),
)

_PLANNERS = {
    'TrajOptPipeline': _trajopt(),
    'TrajOptIfoptPipeline': _trajopt_ifopt(),
    'OMPLPipeline': _ompl(),
    'FreespacePipeline': _ompl() + _trajopt(),
    'FreespaceIfoptPipeline': _ompl() + _trajopt_ifopt(),
    'CartesianPipeline': _descartes('float') + _trajopt(),
    'DescartesFPipeline': _descartes('float'),
    'DescartesDPipeline': _descartes('double'),
    'DescartesFNPCPipeline': _descartes('float'),
    'DescartesDNPCPipeline': _descartes('double'),
}


def groups_for(pipeline: str) -> Tuple[Group, ...]:
    """The groups ``pipeline`` reads, in the order its tasks run."""
    if pipeline not in _PLANNERS:
        raise ValueError(f'unknown pipeline {pipeline!r}')
    check = () if pipeline.endswith('NPCPipeline') else (_CONTACT_CHECK,)
    return (_MIN_LENGTH,) + _PLANNERS[pipeline] + check + _TIMING
