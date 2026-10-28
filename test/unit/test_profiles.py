import pathlib

import pytest
from tesseract_planning_instruction_msgs.msg import CompositeInstruction, MoveInstruction
from tesseract_planning_profile_msgs.msg import (
    CollisionCheckConfig,
    ProfilePoly,
    RRTConnectConfigurator,
)

from revised_planning_client_py.profiles import (
    check_profile_names,
    fill_message,
    load_profiles,
    profile_dictionary,
    profile_names_used,
)

PACKAGED = pathlib.Path(__file__).resolve().parents[2] / 'config' / 'planner_profiles.yaml'


def ompl(planners, **solver):
    return {'ompl_real_vector_move': {'solver_config': {'planners': planners, **solver}}}


def test_one_entry_per_namespace_name_and_type():
    dictionary = profile_dictionary({
        'NS': {'A': {'trajopt_default_move': {}, 'trajopt_default_composite': {}}},
        'OMPL': {'B': ompl([{'rrt_connect': {}}])},
    })
    keys = [(e.profile_namespace, e.profile_name) for e in dictionary.entries]
    assert keys == [('NS', 'A'), ('NS', 'A'), ('OMPL', 'B')]
    assert len(dictionary.entries[0].profile.trajopt_default_move) == 1
    assert len(dictionary.entries[1].profile.trajopt_default_composite) == 1


def test_planner_union_from_a_mapping():
    entry = profile_dictionary({'N': {'P': ompl(
        [{'rrt_connect': {'range': 0.5}}, {'prm_star': None}], planning_time=2)}}).entries[0]
    solver = entry.profile.ompl_real_vector_move[0].solver_config[0]
    assert list(solver.planning_time) == [2.0]  # YAML integer 2 becomes a float
    assert solver.planners[0].rrt_connect == [RRTConnectConfigurator(range=[0.5])]
    assert solver.planners[0].prm_star == []
    assert len(solver.planners[1].prm_star) == 1


@pytest.mark.parametrize('spec, match', [
    ({'N': {'P': {'ompl_move': {}}}}, r'profiles\.N\.P.*ompl_real_vector_move'),
    ({'N': {'P': ompl([{'rrtconnect': {}}])}}, 'rrt_connect'),
    ({'N': {'P': ompl([], planing_time=1)}}, r'solver_config\[0\]\.planing_time'),
    ({'N': {'P': {}}}, 'profiles.N.P'),
    (None, "'profiles'"),
], ids=['unknown-type', 'unknown-planner', 'misspelt-field', 'no-types', 'no-profiles'])
def test_invalid_specs_name_the_path_and_the_choices(spec, match):
    with pytest.raises(ValueError, match=match):
        profile_dictionary(spec)


def test_enum_fields_take_names():
    msg = fill_message(CollisionCheckConfig(), {'evaluator_type': 'lvs_discrete'})
    assert list(msg.evaluator_type) == [CollisionCheckConfig.EVALUATOR_LVS_DISCRETE]
    with pytest.raises(ValueError, match='LVS_DISCRETE'):
        fill_message(CollisionCheckConfig(), {'evaluator_type': 'nope'})


def test_packaged_profiles_load():
    names = {e.profile_name for e in load_profiles(str(PACKAGED)).entries}
    assert 'DEFAULT' in names


def test_packaged_profiles_cover_every_pipeline_step():
    entries = load_profiles(str(PACKAGED)).entries
    namespaces = {e.profile_namespace for e in entries}
    assert namespaces >= {
        'OMPLMotionPlannerTask', 'TrajOptMotionPlannerTask', 'TrajOptIfoptMotionPlannerTask',
        'DescartesMotionPlannerTask', 'SimpleMotionPlannerTask', 'MinLengthTask',
        'DiscreteContactCheckTask', 'IterativeSplineParameterizationTask',
    }
    # Exactly one alternative per entry, as the server requires.
    for entry in entries:
        filled = [f for f in entry.profile.get_fields_and_field_types()
                  if getattr(entry.profile, f)]
        assert len(filled) == 1, (entry.profile_namespace, entry.profile_name, filled)


def test_packaged_descartes_entries_cover_float_and_double():
    kinds = {
        f for e in load_profiles(str(PACKAGED)).entries
        if e.profile_namespace == 'DescartesMotionPlannerTask'
        for f in e.profile.get_fields_and_field_types() if getattr(e.profile, f)
    }
    assert kinds == {
        'descartes_default_move_float', 'descartes_default_move_double',
        'descartes_ladder_graph_solver_float', 'descartes_ladder_graph_solver_double',
    }


@pytest.mark.parametrize('field, body', [
    ('trajopt_osqp_solver', {'opt_params': {'max_iter': 80}, 'settings': {'max_iter': 4000}}),
    ('trajopt_ifopt_default_move', {'joint_cost_config': {'coeff': [1.0, 2.0]}}),
    ('trajopt_ifopt_default_composite', {'smooth_accelerations': True}),
    ('trajopt_ifopt_osqp_solver', {'opt_params': {'max_iterations': 80}, 'settings': {'rho': 0.2}}),
    ('descartes_default_move_float', {'vertex_contact_manager_config': {'default_margin': 0.01}}),
    ('descartes_ladder_graph_solver_double', {'num_threads': 4}),
    ('simple_fixed_size_assign', {'freespace_steps': 4}),
    ('simple_lvs_assign_no_ik', {'min_steps': 3}),
    ('min_length', {'min_length': 30}),
    ('contact_check', {'collision_check_config': {'evaluator_type': 'LVS_CONTINUOUS'}}),
    ('iterative_spline_composite', {'max_velocity_scaling_factor': 0.2}),
    ('iterative_spline_move', {'max_velocity_scaling_factor': 0.2}),
])
def test_every_new_profile_type_loads(field, body):
    entry = profile_dictionary({'NS': {'N': {field: body}}}).entries[0]
    assert len(getattr(entry.profile, field)) == 1
    assert sum(len(getattr(entry.profile, f)) for f in entry.profile.get_fields_and_field_types()) == 1


def test_profile_poly_lists_every_type_the_yaml_header_documents():
    documented = {
        'ompl_real_vector_move', 'trajopt_default_move', 'trajopt_default_composite',
        'trajopt_osqp_solver', 'trajopt_ifopt_default_move', 'trajopt_ifopt_default_composite',
        'trajopt_ifopt_osqp_solver', 'descartes_default_move_float', 'descartes_default_move_double',
        'descartes_ladder_graph_solver_float', 'descartes_ladder_graph_solver_double',
        'simple_fixed_size', 'simple_fixed_size_assign', 'simple_fixed_size_assign_no_ik',
        'simple_lvs', 'simple_lvs_assign', 'simple_lvs_assign_no_ik', 'simple_lvs_no_ik',
        'min_length', 'contact_check', 'iterative_spline_composite', 'iterative_spline_move',
    }
    assert set(ProfilePoly().get_fields_and_field_types()) == documented


def test_optional_numbers_take_a_plain_value():
    entry = profile_dictionary({'N': {'P': {'trajopt_osqp_solver': {'opt_params': {
        'max_time': 5.0, 'min_approx_improve_frac': 0.001}}}}}).entries[0]
    params = entry.profile.trajopt_osqp_solver[0].opt_params[0]
    assert list(params.max_time) == [5.0]
    assert list(params.min_approx_improve_frac) == [0.001]


def test_load_error_names_the_file(tmp_path):
    path = tmp_path / 'p.yaml'
    path.write_text('profiles: {N: {P: {bad: {}}}}')
    with pytest.raises(ValueError, match=str(path)):
        load_profiles(str(path))


def program(*profiles, composite='DEFAULT'):
    moves = [MoveInstruction(profile=p) for p in profiles]
    return CompositeInstruction(profile=composite, instructions=moves)


def test_profile_names_used_includes_the_composite():
    assert profile_names_used(program('A', 'B', composite='C')) == {'A', 'B', 'C'}


def test_check_profile_names():
    defined = profile_dictionary({'N': {'MINE': {'trajopt_default_move': {}}}})
    check_profile_names(program('DEFAULT', 'MINE'), defined)
    with pytest.raises(ValueError, match='TYPO.*defined: MINE'):
        check_profile_names(program('TYPO'), defined)


def test_a_field_left_out_stays_empty_so_the_server_keeps_its_default():
    entry = profile_dictionary({'N': {'P': ompl([], planning_time=1.5)}}).entries[0]
    solver = entry.profile.ompl_real_vector_move[0].solver_config[0]
    assert list(solver.planning_time) == [1.5]
    assert list(solver.max_solutions) == []
    assert list(solver.simplify) == []
    assert list(solver.optimize) == []
    # The profile's other configs were not sent either.
    profile = entry.profile.ompl_real_vector_move[0]
    assert list(profile.contact_manager_config) == []
    assert list(profile.collision_check_config) == []


def test_optional_values_take_the_python_type_of_the_field():
    entry = profile_dictionary({'N': {'P': ompl([], planning_time=10, max_solutions=4,
                                                simplify=True)}}).entries[0]
    solver = entry.profile.ompl_real_vector_move[0].solver_config[0]
    assert list(solver.planning_time) == [10.0]
    assert list(solver.max_solutions) == [4]
    assert list(solver.simplify) == [True]
