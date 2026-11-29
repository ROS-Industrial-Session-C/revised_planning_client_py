"""Tesseract's checkTrajectory on a plan: its settings (a ContactCheckProfile) and its contacts.

The check starts from the settings the plan's DiscreteContactCheckTask had: the plan's entry under
the program profile's name, else Tesseract's defaults, filled in by the server's own converters
(resolve_profiles). Four of them can be changed for a check. No ROS calls, no widgets.
"""

import copy
from dataclasses import dataclass
from typing import List, Sequence, Tuple

from tesseract_planning_profile_msgs.msg import (
    CollisionCheckConfig, ContactCheckProfile, ProfileDictionary, ProfileEntry, ProfilePoly)

from revised_planning_client_py.profiles import profile_dictionary

NAMESPACE = 'DiscreteContactCheckTask'
CHECK_TYPES = ('DISCRETE', 'LVS_DISCRETE', 'CONTINUOUS', 'LVS_CONTINUOUS')
EXIT_CONDITIONS = ('FIRST', 'ONE_PER_STEP', 'ALL')


@dataclass(frozen=True)
class CheckSettings:
    check_type: str                       # CollisionCheckConfig.type
    longest_valid_segment_length: float   # used by the LVS types
    default_margin: float                 # m: pairs closer than this are contacts
    exit_condition: str


def request_dictionary(spec, program_profile: str) -> ProfileDictionary:
    """The one contact check entry the plan was made with: to be resolved by the server."""
    if spec:
        for entry in profile_dictionary(spec).entries:
            if (entry.profile_namespace, entry.profile_name) == (NAMESPACE, program_profile) \
                    and entry.profile.contact_check:
                return ProfileDictionary(entries=[entry])
    return ProfileDictionary(entries=[ProfileEntry(
        profile_namespace=NAMESPACE, profile_name=program_profile,
        profile=ProfilePoly(contact_check=[ContactCheckProfile()]))])


def settings_of(profile: ContactCheckProfile) -> CheckSettings:
    """The editable settings of a resolved ContactCheckProfile."""
    check, manager = profile.collision_check_config[0], profile.contact_manager_config[0]
    return CheckSettings(
        _name(check.evaluator_type[0], 'EVALUATOR_', CHECK_TYPES),
        float(check.longest_valid_segment_length[0]), float(manager.default_margin[0]),
        _name(check.exit_condition[0], 'EXIT_', EXIT_CONDITIONS))


def pair_margin_count(profile: ContactCheckProfile) -> int:
    return len(profile.contact_manager_config[0].pair_margins)


def with_settings(profile: ContactCheckProfile, settings: CheckSettings) -> ContactCheckProfile:
    """A copy of the resolved profile with ``settings``; everything else stays as it was."""
    if settings.check_type not in CHECK_TYPES or settings.exit_condition not in EXIT_CONDITIONS:
        raise ValueError(f'unknown check type or exit condition: {settings}')
    if not settings.longest_valid_segment_length > 0:
        raise ValueError('longest_valid_segment_length must be positive')
    changed = copy.deepcopy(profile)
    check, manager = changed.collision_check_config[0], changed.contact_manager_config[0]
    check.evaluator_type = [getattr(CollisionCheckConfig, f'EVALUATOR_{settings.check_type}')]
    check.longest_valid_segment_length = [float(settings.longest_valid_segment_length)]
    check.exit_condition = [getattr(CollisionCheckConfig, f'EXIT_{settings.exit_condition}')]
    manager.default_margin = [float(settings.default_margin)]
    return changed


def _name(value: int, prefix: str, names: Sequence[str]) -> str:
    for name in names:
        if getattr(CollisionCheckConfig, prefix + name) == value:
            return name
    raise ValueError(f'unknown {prefix} value {value}')


def step_text(contact) -> str:
    """As Tesseract's summary writes it: step with the substep as the decimal."""
    value = contact.step + (contact.substep / contact.substeps if contact.substeps > 0 else 0.0)
    return f'{value:.1f}'


def contact_pose(contact) -> Tuple[float, ...]:
    """The joint values to draw for a contact: state0, or for a continuous check the place
    between state0 and state1 that Tesseract names (cc_time)."""
    times = [t for t in contact.cc_time if 0.0 <= t <= 1.0]
    fraction = max(times) if times else 0.0
    return tuple(a + (b - a) * fraction for a, b in zip(contact.state0, contact.state1))


def contact_option(number: int, contact) -> str:
    return (f'{number}. step {step_text(contact)} · {contact.link_names[0]} – {contact.link_names[1]} · '
            f'{contact.distance:.4f} m')


def summary_lines(summary: str, limit: int = 25) -> List[str]:
    """Tesseract's condensed summary, cut after ``limit`` lines."""
    lines = [line for line in summary.splitlines() if line.strip()]
    if len(lines) <= limit:
        return lines
    return lines[:limit] + [f'… {len(lines) - limit} more lines']
