from revised_planning_client_py import trajectory_checks as checks


def test_joint_names_match_in_any_order():
    assert checks.check_joint_names(['a', 'b'], ['b', 'a']) is None


def test_joint_names_mismatch():
    assert 'do not match' in checks.check_joint_names(['a'], ['a', 'b'])


def test_times_must_increase():
    assert checks.check_times([0.0, 0.5, 1.0]) is None
    assert 'waypoint 2' in checks.check_times([0.0, 0.5, 0.5])
    assert checks.check_times([0.0]) is not None


def test_start_within_tolerance():
    assert checks.check_start([0.0, 1.0], ['a', 'b'], {'a': 0.01, 'b': 1.0}, 0.05) is None


def test_start_too_far():
    error = checks.check_start([0.0], ['a'], {'a': 0.5}, 0.05)
    assert "'a'" in error and 'plan again' in error


def test_start_missing_joint_state():
    assert 'no current' in checks.check_start([0.0], ['a'], {}, 0.05)


def test_reorder():
    assert checks.reorder(['a', 'b'], [[1, 2], [3, 4]], ['b', 'a']) == [[2, 1], [4, 3]]
