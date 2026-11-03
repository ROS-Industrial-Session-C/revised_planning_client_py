"""Plain-Python checks on a trajectory before it is sent to a controller."""

from typing import Dict, List, Optional, Sequence


def check_joint_names(
    trajectory_joints: Sequence[str], controller_joints: Sequence[str]
) -> Optional[str]:
    """Return an error if the controller does not own the same joints."""
    if set(trajectory_joints) != set(controller_joints):
        return (
            f'trajectory joints {sorted(trajectory_joints)} do not match '
            f'controller joints {sorted(controller_joints)}'
        )
    return None


def check_times(times: Sequence[float]) -> Optional[str]:
    """Return an error unless the times strictly increase."""
    if len(times) < 2:
        return 'trajectory needs at least two waypoints'
    for index in range(1, len(times)):
        if times[index] <= times[index - 1]:
            return (
                f'time_from_start does not increase at waypoint {index} '
                f'({times[index - 1]:.4f} -> {times[index]:.4f} s)'
            )
    return None


def check_start(
    first_positions: Sequence[float],
    joint_names: Sequence[str],
    current: Dict[str, float],
    tolerance: float,
) -> Optional[str]:
    """Return an error if the robot is not at the trajectory's first point."""
    for name, planned in zip(joint_names, first_positions):
        if name not in current:
            return f"no current /joint_states value for '{name}'"
        if abs(current[name] - planned) > tolerance:
            return (
                f"'{name}' is at {current[name]:.4f} rad but the plan starts "
                f'at {planned:.4f} rad (tolerance {tolerance} rad); '
                'the robot moved since planning, plan again'
            )
    return None


def reorder(
    joint_names: Sequence[str],
    rows: Sequence[Sequence[float]],
    order: Sequence[str],
) -> List[List[float]]:
    """Reorder each row's columns from joint_names order to the given order."""
    index = {name: i for i, name in enumerate(joint_names)}
    return [[row[index[name]] for name in order] for row in rows]
