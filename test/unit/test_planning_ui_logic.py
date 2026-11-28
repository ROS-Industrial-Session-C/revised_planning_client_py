"""The rules the planning UI must not get wrong: what is previewed, what a plan reached, playback,
the plan history and editing profiles. The server is faked; its real behaviour for profiles is
pinned by test_profile_resolver in tesseract_planning_kinematics."""
import math

from revised_planning_client_py.planning_ui import planner_help, profile_fields
from revised_planning_client_py.planning_ui.ik_choice import Contact, Solution, configurations, static_pairs
from revised_planning_client_py.planning_ui.model import CartesianTarget, JointTarget, Move, Pose, Program
from revised_planning_client_py.planning_ui.plan_history import PlanInput, input_changes
from revised_planning_client_py.planning_ui.plan_match import match
from revised_planning_client_py.planning_ui.profile_editor import RESET, ProfileEditor
from revised_planning_client_py.planning_ui.profile_groups import groups_for
from revised_planning_client_py.planning_ui.profile_set import ProfileSet
from revised_planning_client_py.planning_web.playback import Playback

DOWN = Pose((-0.2, 0.7, 0.35), (0.0, 1.0, 0.0, 0.0))


def program(**changes):
    return Program(moves=[Move(CartesianTarget(DOWN))], **changes)


def test_pin_and_unpin_keep_the_pose():
    edited = program()
    edited.pin(0, ('a', 'b'), [0.1, 0.2])
    assert isinstance(edited.moves[0].target, JointTarget) and edited.moves[0].target.pinned_from == DOWN
    edited.unpin(0)
    assert edited.moves[0].target == CartesianTarget(DOWN)


def test_ik_copies_are_one_configuration_and_a_free_copy_beats_a_nearer_colliding_one():
    fixed = Contact('base', 'upper_arm', 0.017)

    def solution(positions, redundant=False, source=0, hit=False):
        contacts = (fixed, Contact('tool', 'table', -0.01)) if hit else (fixed,)
        return Solution(tuple(positions), True, redundant, source, hit, contacts)

    solutions = [solution([0.0, 1.0]), solution([2 * math.pi, 1.0], True), solution([-2 * math.pi, 1.0], True, hit=True),
                 solution([1.0, -1.0], source=3, hit=True)]
    free, colliding = configurations(solutions, reference=[-6.0, 1.0], ignore=static_pairs(solutions[:3]))
    assert free.members == [0, 1, 2] and free.best == 0 and free.free_members == 2
    assert colliding.notes == ['in collision']


def test_a_plan_in_another_configuration_than_previewed_is_flagged():
    points = [(0.0, 0.0), (1.0, 0.5), (1.0 + 2 * math.pi, 1.0)]
    tcp = [Pose((x, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) for x in (0.0, 1.5, 2.0)]
    targets = [CartesianTarget(tcp[1]), CartesianTarget(tcp[2])]
    first, last = match(points, tcp, ('a', 'b'), targets, [(0.75, 0.75), (1.0, 1.0)])
    assert (first.index, first.differs_from_preview) == (1, True)
    assert (last.index, last.differs_from_preview) == (2, False)  # 2 pi apart is the same arm pose


def test_every_pipeline_has_its_settings_and_ompl_is_previewed_with_its_zero_seed():
    for name in planner_help.PIPELINE_NAMES:
        for group in groups_for(name):
            profile_fields.profile_class(group.profile_type)
        checked = any(g.profile_type == 'contact_check' for g in groups_for(name))
        assert checked == planner_help.pipeline(name).contact_check
    assert planner_help.ik_seed_for('OMPLPipeline', [1, 2], [3, 4]) == []
    assert planner_help.ik_seed_for('TrajOptPipeline', [1, 2], [3, 4]) == [3, 4]


def test_playback_follows_the_planned_times_and_stops_at_the_end():
    playback = Playback([0.0, 1.0, 3.0], [(0.0,), (1.0,), (5.0,)])
    playback.play()
    playback.advance(1.0, speed=0.5)
    assert playback.positions() == (0.5,)
    playback.advance(10.0)
    assert (playback.playing, playback.positions()) == (False, (5.0,))


def test_a_plan_keeps_what_was_sent_even_when_it_changes_later():
    profiles = {'T': {'A': {'min_length': {'min_length': 5}}}}
    first = PlanInput.of(program(), profiles, False, 'base_link', (0.0,), 'test')
    profiles['T']['A']['min_length']['min_length'] = 9
    second = PlanInput.of(program(), profiles, True, 'base_link', (0.0,), 'test')
    assert input_changes(first, second) == ['setting T.A.min_length.min_length: 5 → 9']


# --- editing profiles ---------------------------------------------------------------------

CHECK = ('DiscreteContactCheckTask', 'DEFAULT', 'contact_check')
LENGTH = ('collision_check_config', 'longest_valid_segment_length')


def contact_check_server(profile_type, settings, done):
    """Like the server's contact check: a block that is sent replaces the profile's."""
    out = []
    for one in settings:
        block = one.get('collision_check_config')
        if block and block.get('longest_valid_segment_length', 1) <= 0:
            done(None, 'longest_valid_segment_length must be positive')
            return
        usual = {'evaluator_type': 'LVS_DISCRETE', 'longest_valid_segment_length': 0.05}
        replaced = {'evaluator_type': 'DISCRETE', 'longest_valid_segment_length': 0.005, **(block or {})}
        out.append({'collision_check_config': usual if block is None else replaced})
    done(out, None)


def apply(profiles, changes):
    got = []
    ProfileEditor(contact_check_server).apply(profiles, *CHECK, changes, lambda r, e: got.append((r, e)))
    return got[0]


def test_only_what_is_changed_changes():
    profiles = ProfileSet()
    report, error = apply(profiles, {LENGTH: 0.02})
    assert error is None
    assert profiles.entry(*CHECK)['collision_check_config']['evaluator_type'] == 'LVS_DISCRETE'
    assert report.kept == ['collision_check_config.evaluator_type = LVS_DISCRETE']


def test_a_reset_goes_back_to_the_default():
    profiles = ProfileSet()
    apply(profiles, {LENGTH: 0.02})
    apply(profiles, {LENGTH: RESET})
    assert not profiles.has_entry(*CHECK) and not profiles.dirty


def test_a_rejected_value_changes_nothing():
    profiles = ProfileSet()
    report, error = apply(profiles, {LENGTH: -1.0})
    assert report is None and 'positive' in error and not profiles.dirty
