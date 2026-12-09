"""Coordinate independent arm owners and preserve per-side failures."""
from collections.abc import Mapping
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass
from threading import Condition, get_ident

from . import errors


@dataclass
class OperationResult:
    operation: str
    values: dict
    errors: dict[str, errors.OpenArmError]

    @property
    def ok(self):
        return bool(self.values) and not self.errors


class Robot:
    """Dispatch a batch to independent owners, with at most one outstanding call per arm."""

    def __init__(self, *, left=None, right=None):
        self.arms = {s: a for s, a in (("left", left), ("right", right)) if a is not None}
        if not self.arms or any(a.side != s for s, a in self.arms.items()):
            raise errors.ConfigurationError("Bind each arm to its own side")
        if left and right and (left.interface == right.interface or
                               (left.session is not None and left.session is right.session)):
            raise errors.ConfigurationError("Each arm needs its own CAN interface and session")
        self.left, self.right = left, right
        # Single-arm Dora sessions stay on their caller's original event loop.
        self._workers = ({s: ThreadPoolExecutor(max_workers=1, thread_name_prefix=f"openarm-{s}")
                          for s in self.arms} if len(self.arms) == 2 else {})
        self._gate = Condition()
        self._inflight = {}
        self._closing = False
        self._shutdown_result = None

    def _release(self, side):
        with self._gate:
            del self._inflight[side]
            self._gate.notify_all()

    def _invoke(self, side, operation, kwargs):
        with self._gate:
            self._inflight[side] = get_ident()
        try:
            arm = self.arms[side]
            value = getattr(arm, operation)(**kwargs)
            if operation == "handle" and arm.last_error is not None:
                raise arm.last_error
            if value is False:
                raise errors.InvalidParameterError("Command not accepted", side=side)
            return value
        finally:
            # Free this arm immediately, even if its peer is still working.
            self._release(side)

    def _dispatch(self, result, calls):
        pending = {}
        if self._workers:
            for side, kwargs in calls.items():
                try:
                    pending[side] = self._workers[side].submit(self._invoke, side, result.operation, kwargs)
                except Exception as exc:
                    self._release(side)
                    result.errors[side] = errors.classify_error(exc, side=side)
        for side, kwargs in calls.items():
            if side in result.errors:
                continue
            try:
                result.values[side] = (pending[side].result() if self._workers else
                                       self._invoke(side, result.operation, kwargs))
            except Exception as exc:
                result.errors[side] = errors.classify_error(exc, side=side)
        return result

    def _run(self, operation, calls):
        result = OperationResult(operation, {}, {})
        ready = {}
        starting = operation == "enable_all" or (operation == "handle" and any(
            isinstance(call, Mapping) and call.get("event") == "command" and call.get("value") == "start"
            for call in calls.values()))
        with self._gate:
            for side, kwargs in calls.items():
                try:
                    if self._closing:
                        raise errors.ConnectionLostError("Robot is closed", side=side)
                    if side not in self.arms:
                        raise errors.ConnectionLostError("Arm not bound", side=side)
                    if side in self._inflight:
                        raise errors.InvalidParameterError("Arm owner is busy", side=side)
                    if starting:
                        self.arms[side]._require_session()
                    ready[side] = kwargs
                except Exception as exc:
                    result.errors[side] = errors.classify_error(exc, side=side)
            if starting and result.errors:
                return result
            # Reserve both sides before dispatch. Never enqueue an ageing command.
            self._inflight.update(dict.fromkeys(ready))
        return self._dispatch(result, ready)

    def enable_all(self):
        return self._run("enable_all", {s: {} for s in self.arms})

    def enable_left(self):
        return self._run("enable_all", {"left": {}})

    def enable_right(self):
        return self._run("enable_all", {"right": {}})

    def get_all_status(self):
        return self._run("get_all_status", {s: {} for s in self.arms})

    def get_left_status(self):
        return self._run("get_all_status", {"left": {}})

    def get_right_status(self):
        return self._run("get_all_status", {"right": {}})

    def handle(self, **by_side):
        """Route owner events, e.g. handle(left={"event": "tick"}, right={"event": "jaw_tick"})."""
        return self._run("handle", by_side)

    def move_joints_mit(self, **by_side):
        return self._run("move_joints_mit", by_side)

    def set_gripper(self, **by_side):
        return self._run("set_gripper", by_side)

    def finish_return(self, **by_side):
        return self._run("finish_return", by_side)

    def disable_all(self, **by_side):
        return self._run("disable_all", {**{s: {} for s in self.arms}, **by_side})

    def shutdown(self):
        with self._gate:
            for side, thread in self._inflight.items():
                if thread == get_ident():
                    error = errors.InvalidParameterError("Owner cannot wait for its own shutdown", side=side)
                    return OperationResult("close", {}, {side: error})
            if self._closing:
                self._gate.wait_for(lambda: self._shutdown_result is not None)
                return self._shutdown_result
            self._closing = True
            self._gate.wait_for(lambda: not self._inflight)
            self._inflight.update(dict.fromkeys(self.arms))
        result = OperationResult("close", {}, {})
        try:
            return self._dispatch(result, {s: {} for s in self.arms})
        finally:
            for worker in self._workers.values():
                worker.shutdown(wait=True)
            with self._gate:
                self._shutdown_result = result
                self._gate.notify_all()
