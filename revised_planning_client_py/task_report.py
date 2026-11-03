"""What the Task Composer did, read from the DOT graph the server returns.

A failed ``PlanningResponse`` only names the node that *aborted* the
pipeline (``ErrorTask``, which every failing node reports to). The node that
actually failed, its message and the time every node took are in
``PlanningResponse.dotgraph``, which the server fills when the request sets
``dotgraph: true``. Parsing is best effort: unreadable input gives an empty
list, never an exception.
"""

import re
from typing import List, NamedTuple

# Every pipeline failure ends in this node; it is the sink, not the cause.
ABORT_SINK = 'ErrorTask'
# Nodes faster than this are left out of the timing line.
MIN_REPORTED_S = 0.005

_NODE = re.compile(r'^node_\w+ \[[^\n]*?label\s*=\s*"((?:[^"\\]|\\.)*)"', re.MULTILINE)
_TIME = re.compile(r'Time: ([0-9.]+)s')
_CODE = re.compile(r'Status Code: (-?\d+)')
_MESSAGE = re.compile(r'Status Msg: (.*?)(?:\\l|$)', re.DOTALL)


class NodeReport(NamedTuple):
    name: str
    seconds: float
    status_code: int
    message: str


def parse_task_graph(dotgraph: str) -> List[NodeReport]:
    """The nodes of ``dotgraph`` that ran, in file order."""
    reports = []
    for match in _NODE.finditer(dotgraph or ''):
        label = match.group(1)
        name = label.split('\\n', 1)[0]
        code, seconds = _CODE.search(label), _TIME.search(label)
        if name.startswith('Subgraph:') or not (code and seconds):
            continue
        message = _MESSAGE.search(label)
        reports.append(NodeReport(
            name=name,
            seconds=float(seconds.group(1)),
            status_code=int(code.group(1)),
            message=_clean(message.group(1)) if message else '',
        ))
    return reports


def failed_nodes(reports: List[NodeReport]) -> List[NodeReport]:
    """The nodes that failed, without the abort sink every failure ends in."""
    return [r for r in reports if r.status_code == 0 and r.name != ABORT_SINK]


def failure_reason(reports: List[NodeReport]) -> str:
    """``'NodeName: message'`` for each failed node, or ``''``."""
    return '; '.join(f'{r.name}: {r.message}' if r.message else r.name
                     for r in failed_nodes(reports))


def format_times(reports: List[NodeReport]) -> str:
    """``'OMPLMotionPlannerTask 1.99s, MinLengthTask 0.01s'``, slowest first."""
    slow = [r for r in reports if r.seconds >= MIN_REPORTED_S]
    slow.sort(key=lambda r: r.seconds, reverse=True)
    return ', '.join(f'{r.name} {r.seconds:.2f}s' for r in slow)


def _clean(message: str) -> str:
    """One line, without the legend line some tasks put in front of the data."""
    lines = [line for line in message.splitlines() if not line.startswith('Format:')]
    return ' '.join(' '.join(lines).split())
