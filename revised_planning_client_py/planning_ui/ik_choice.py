"""Group IK solutions into arm configurations and pick what to show. No ROS.

A solver returns up to 8 solutions for a UR arm; the +-2 pi copies of joints that can turn more
than a full revolution multiply them (128 for the UR5e). The planner treats every copy as a
different joint pose, but the arm looks the same, so the UI lists configurations and, for each,
the copy closest to a reference pose (the previous waypoint).
"""

from dataclasses import dataclass, field
import math
from typing import Dict, FrozenSet, Iterable, List, Optional, Sequence, Tuple

Pair = FrozenSet[str]


@dataclass(frozen=True)
class Contact:
    link_a: str
    link_b: str
    distance: float  # m, negative = penetration

    @property
    def pair(self) -> Pair:
        return frozenset((self.link_a, self.link_b))


@dataclass(frozen=True)
class Solution:
    positions: Tuple[float, ...]
    within_limits: bool
    redundant: bool
    source_index: int
    in_collision: bool
    contacts: Tuple[Contact, ...] = ()


@dataclass
class Configuration:
    """One solver solution with its copies."""

    index: int                        # row: usable and nearest the reference first
    members: List[int]                # indices into the solution list, source first
    best: int                         # member closest to the reference
    free_members: int                 # collision-free members within limits
    label: str = ''
    closest: Optional[Contact] = None  # closest meaningful contact of ``best``
    notes: List[str] = field(default_factory=list)


def joint_distance(a: Sequence[float], b: Sequence[float]) -> float:
    return math.sqrt(sum((x - y) ** 2 for x, y in zip(a, b)))


def static_pairs(solutions: Sequence[Solution], tolerance: float = 1e-3) -> FrozenSet[Pair]:
    """Pairs reported at the same distance in every solution: they do not depend on the pose.

    Needs at least two solutions that differ; a single pose proves nothing.
    """
    poses = {tuple(round(v, 6) for v in s.positions) for s in solutions}
    if len(poses) < 2:
        return frozenset()
    distances: Dict[Pair, List[float]] = {}
    for solution in solutions:
        for contact in solution.contacts:
            distances.setdefault(contact.pair, []).append(contact.distance)
    return frozenset(
        pair for pair, values in distances.items()
        if len(values) == len(solutions) and max(values) - min(values) <= tolerance
    )


def closest_contact(contacts: Iterable[Contact], ignore: FrozenSet[Pair] = frozenset()) -> Optional[Contact]:
    meaningful = [c for c in contacts if c.pair not in ignore]
    return min(meaningful, key=lambda c: c.distance) if meaningful else None


def configurations(solutions: Sequence[Solution],
                   reference: Optional[Sequence[float]],
                   ignore: FrozenSet[Pair] = frozenset()) -> List[Configuration]:
    """Group by source solution; ``best`` is the usable copy closest to ``reference``.

    Usable = within limits, collision-free preferred. Without a reference the source itself is best.
    """
    groups: Dict[int, List[int]] = {}
    for index, solution in enumerate(solutions):
        source = index if not solution.redundant else solution.source_index
        groups.setdefault(source, []).append(index)

    out = []
    for number, (source, members) in enumerate(sorted(groups.items())):
        members.sort(key=lambda i: (solutions[i].redundant, i))

        def rank(i):
            s = solutions[i]
            distance = joint_distance(s.positions, reference) if reference is not None else (0.0 if i == source else 1.0)
            return (not s.within_limits, s.in_collision, distance)

        best = min(members, key=rank)
        free = sum(1 for i in members if solutions[i].within_limits and not solutions[i].in_collision)
        config = Configuration(number, members, best, free)
        config.closest = closest_contact(solutions[best].contacts, ignore)
        config.label = describe(solutions[source].positions)
        if not solutions[best].within_limits:
            config.notes.append('outside the joint limits')
        if solutions[best].in_collision:
            config.notes.append('in collision')
        out.append(config)
    # Usable ones first, nearest the reference first: the likeliest at the top.
    out.sort(key=lambda c: (bool(c.notes), joint_distance(solutions[c.best].positions, reference)
                            if reference is not None else c.index))
    for number, config in enumerate(out):
        config.index = number
    return out


def describe(positions: Sequence[float]) -> str:
    """Joint values in degrees: neutral, so the label never names the configuration wrongly."""
    return ' '.join(f'{math.degrees(v):+.0f}' for v in positions)


def nearest_member(config: Configuration, solutions: Sequence[Solution], reference: Sequence[float]) -> int:
    """The member of ``config`` closest to ``reference`` among the usable ones (for pinning)."""
    usable = [i for i in config.members if solutions[i].within_limits] or config.members
    return min(usable, key=lambda i: joint_distance(solutions[i].positions, reference))
