"""The planning server's own environment services (tesseract_msgs): information and changes.

``<monitor_namespace>/get_tesseract_information`` answers from the live environment;
``<monitor_namespace>/modify_tesseract`` applies environment commands to it, for every client.
Every call takes ``done(response, error)``, run on the ROS executor thread. A call without a reply
in time ends with an error. Nothing is sent twice: a change that was not answered may still have
been applied.
"""

import threading
import time
from typing import Callable, Optional, Sequence

from tesseract_msgs.srv import GetEnvironmentInformation, ModifyEnvironment

Done = Callable[[object, Optional[str]], None]
TIMEOUT = 10.0      # s to wait for a reply
CHECK_PERIOD = 0.5  # s between looks for late replies


class EnvironmentClient:
    def __init__(self, node, monitor_namespace: str = 'revised_planning_server', run=None):
        self._run = run or (lambda function: function())
        self.namespace = monitor_namespace.strip('/')
        self._info = node.create_client(GetEnvironmentInformation, f'/{self.namespace}/get_tesseract_information')
        self._modify = node.create_client(ModifyEnvironment, f'/{self.namespace}/modify_tesseract')
        self._waiting = {}  # future -> (deadline, client, done)
        self._lock = threading.Lock()
        node.create_timer(CHECK_PERIOD, self._expire)

    def ready(self) -> bool:
        return self._info.service_is_ready()

    def info(self, flags: int, done: Done) -> None:
        """``flags``: GetEnvironmentInformation.Request constants, or-ed; 0 gives id and revision."""
        self._call(self._info, GetEnvironmentInformation.Request(flags=flags), done)

    def modify(self, environment_id: str, commands: Sequence, done: Done) -> None:
        """Apply ``commands`` on top of the current revision. The environment stops at the first
        command it rejects; the ones before it stay applied."""
        request = ModifyEnvironment.Request(id=environment_id, append=True, commands=list(commands))
        self._call(self._modify, request, done)

    def _call(self, client, request, done: Done) -> None:
        if not client.service_is_ready():
            done(None, f'the planning server service {client.srv_name} is not available')
            return

        def finished(future):
            with self._lock:
                if self._waiting.pop(future, None) is None:
                    return  # given up
            try:
                response = future.result()
            except Exception as error:  # noqa: BLE001
                done(None, str(error))
                return
            if not response.success:
                done(None, f'{client.srv_name} reported failure')
                return
            done(response, None)

        def send():
            future = client.call_async(request)
            with self._lock:
                self._waiting[future] = (time.monotonic() + TIMEOUT, client, done)
            future.add_done_callback(finished)

        self._run(send)

    def _expire(self) -> None:
        now = time.monotonic()
        with self._lock:
            late = [(future, entry) for future, entry in self._waiting.items() if now >= entry[0]]
            for future, _ in late:
                del self._waiting[future]
        for future, (_, client, done) in late:
            client.remove_pending_request(future)
            done(None, f'no reply from {client.srv_name}')
