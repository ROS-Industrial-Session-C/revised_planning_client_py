from types import SimpleNamespace
from unittest.mock import MagicMock

from action_msgs.msg import GoalStatus
from control_msgs.action import FollowJointTrajectory
import pytest

from revised_planning_client_py.trajectory_executor import TrajectoryExecutor


def _finish(status, error_code=FollowJointTrajectory.Result.SUCCESSFUL):
    """Run the result callback on a stand-in node holding one stored plan."""
    logger = MagicMock()
    node = SimpleNamespace(
        _goal_handle=object(),
        _stored='plan',
        _clear_after_success=True,
        get_logger=lambda: logger,
    )
    result = SimpleNamespace(
        status=status,
        result=SimpleNamespace(error_code=error_code, error_string=''),
    )
    TrajectoryExecutor._result_callback(node, SimpleNamespace(result=lambda: result))
    return node, logger


def test_succeeded_goal_clears_the_plan():
    node, logger = _finish(GoalStatus.STATUS_SUCCEEDED)

    assert node._goal_handle is None
    assert node._stored is None
    logger.info.assert_called_once_with('Trajectory executed')


def test_cancelled_goal_is_not_reported_as_executed():
    # The controller leaves error_code at 0 (SUCCESSFUL) when a goal is cancelled.
    node, logger = _finish(GoalStatus.STATUS_CANCELED)

    assert node._goal_handle is None
    assert node._stored == 'plan'
    logger.info.assert_not_called()
    logger.warn.assert_called_once()


@pytest.mark.parametrize(
    'status, error_code',
    [
        (GoalStatus.STATUS_ABORTED, FollowJointTrajectory.Result.SUCCESSFUL),
        (GoalStatus.STATUS_ABORTED, FollowJointTrajectory.Result.PATH_TOLERANCE_VIOLATED),
        (GoalStatus.STATUS_SUCCEEDED, FollowJointTrajectory.Result.GOAL_TOLERANCE_VIOLATED),
    ],
)
def test_failed_goal_keeps_the_plan_and_logs_an_error(status, error_code):
    node, logger = _finish(status, error_code)

    assert node._stored == 'plan'
    logger.info.assert_not_called()
    logger.error.assert_called_once()
