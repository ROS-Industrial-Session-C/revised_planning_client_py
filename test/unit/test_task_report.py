import pathlib

from revised_planning_client_py.task_report import (
    failed_nodes,
    failure_reason,
    format_times,
    parse_task_graph,
)

DATA = pathlib.Path(__file__).resolve().parents[1] / 'data'
# Real graphs from the sim server: OMPL found a path, then the contact check
# found the gripper 1.3 mm inside the table; and a TrajOptPipeline success.
FAILED = (DATA / 'ompl_contact_check_failed.dot').read_text()
SUCCEEDED = (DATA / 'trajopt_ok.dot').read_text()


def test_failure_names_the_node_that_failed_not_the_abort_sink():
    reports = parse_task_graph(FAILED)
    assert [r.name for r in failed_nodes(reports)] == ['DiscreteContactCheckTask']
    assert failure_reason(reports) == (
        'DiscreteContactCheckTask: Contact(s) found: '
        'Step 11.1: [egp64_right_finger, table] @ -0.0013'
    )


def test_node_times_and_statuses_are_read():
    by_name = {r.name: r for r in parse_task_graph(FAILED)}
    assert by_name['OMPLMotionPlannerTask'].seconds == 1.993
    assert by_name['OMPLMotionPlannerTask'].message == 'Found valid solution'
    assert by_name['OMPLMotionPlannerTask'].status_code == 1
    assert format_times(parse_task_graph(FAILED)).startswith('OMPLMotionPlannerTask 1.99s')


def test_a_successful_graph_has_no_failures():
    reports = parse_task_graph(SUCCEEDED)
    assert reports
    assert failed_nodes(reports) == []
    assert failure_reason(reports) == ''


def test_unreadable_input_gives_nothing():
    assert parse_task_graph('') == []
    assert parse_task_graph(None) == []
    assert parse_task_graph('digraph { not a task graph') == []
