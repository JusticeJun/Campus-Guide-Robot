"""Command acknowledgements must publish the telemetry that justified them."""
from concurrent.futures import Future
import threading
import pytest

from campus_mission.bridge import RosBridge
from campus_mission.ros_worker import _PlanRequest


def test_plan_wait_handles_early_completion_cancel_and_timeout():
    running = threading.Event()
    running.set()
    future = Future()
    request = _PlanRequest()
    future.set_result('planned')
    assert request.wait(future, 1.0, running) == 'planned'
    request.cancel()
    with pytest.raises(RuntimeError, match='취소'):
        request.wait(future, 1.0, running)
    with pytest.raises(RuntimeError, match='초과'):
        _PlanRequest().wait(Future(), 0.001, running)


def test_plan_cancel_wakes_an_unfinished_action():
    request = _PlanRequest()
    running = threading.Event()
    running.set()
    registered = threading.Event()

    class Pending(Future):
        def add_done_callback(self, callback):
            super().add_done_callback(callback)
            registered.set()

    def cancel():
        if registered.wait(2):
            request.cancel()

    thread = threading.Thread(target=cancel)
    thread.start()
    try:
        with pytest.raises(RuntimeError, match='취소'):
            request.wait(Pending(), 2, running)
    finally:
        thread.join()


def test_arm_ack_updates_cache_before_handoff_and_old_poll_cannot_undo_it():
    bridge = RosBridge.__new__(RosBridge)
    bridge.state = {'status_monotonic': 1, 'fcu': {'armed': False}}
    bridge.lock = threading.Lock()
    armed = {'status_monotonic': 3, 'fcu': {'armed': True, 'mode': 'GUIDED'}}
    arm, status = Future(), Future()
    bridge.pending = {'arm': arm, 'status': status}
    observed = []
    arm.add_done_callback(lambda _: observed.append(bridge.state))
    status.add_done_callback(lambda _: observed.append(bridge.state))
    messages = iter([
        {'id': 'arm', 'result': {'armed': True}, 'state': armed},
        {'state': {'status_monotonic': 2, 'fcu': {'armed': False}}},
        {'id': 'status', 'result': armed},
    ])

    class Pipe:
        def recv(self):
            try:
                return next(messages)
            except StopIteration:
                raise EOFError

    bridge.pipe = Pipe()
    bridge._read()
    assert arm.result() == {'armed': True}
    assert observed == [armed, armed]
    assert not bridge.pending
