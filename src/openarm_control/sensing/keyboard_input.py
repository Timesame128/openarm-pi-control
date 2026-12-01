"""Pure shared key/deadman state. No owner, controller, GUI or I/O."""
import copy
import numpy as np
from openarm_control.recording.demonstrations import CLOCK
from openarm_control.sensing.observations import integer


class KeyIntentState:
    def __init__(self, bindings, deadman_key, input_timeout_ns):
        self.bindings = bindings
        self.deadman_key = deadman_key
        self.input_timeout_ns = input_timeout_ns
        self.held = set()
        self.stopped = False
        self.last_received = None
        self.last_sample = -1
        self.event_ids = set()
        self.pending_events = []

    def feed(self, event, *, allow_delayed_delivery=False):
        if set(event) != {"event_id", "received_ns", "clock_domain", "kind", "key"}:
            raise ValueError("Expected explicit host-received keyboard event fields")
        if (not isinstance(event["event_id"], str) or not event["event_id"]
                or event["event_id"] in self.event_ids):
            raise ValueError("Missing or repeated event ID")
        stamp = integer(event["received_ns"], "received_ns")
        if event["clock_domain"] != CLOCK:
            raise ValueError("Keyboard receive time must use the robot host clock")
        if (not allow_delayed_delivery and stamp <= self.last_sample) or (self.last_received is not None and stamp < self.last_received):
            raise ValueError("Backdated keyboard event")
        kind, key = event["kind"], event["key"]
        if kind in ("key_down", "key_up"):
            if key != self.deadman_key and key not in self.bindings:
                raise ValueError("Unmapped key")
        elif kind in ("heartbeat", "focus_lost", "stop"):
            if key is not None:
                raise ValueError("Non-key events require key=null")
        else:
            raise ValueError("Unknown keyboard event")
        if self.last_received is not None and stamp-self.last_received > self.input_timeout_ns:
            self.held.clear()
        if kind in ("focus_lost", "stop"):
            self.held.clear()
            self.stopped = self.stopped or kind == "stop"
        elif not self.stopped:
            if kind == "key_down":
                self.held.add(key)  # OS repeat does not accumulate another delta.
            elif kind == "key_up":
                self.held.discard(key)
                if key == self.deadman_key:
                    self.held.clear()
        self.last_received = stamp
        self.event_ids.add(event["event_id"])
        self.pending_events.append(copy.deepcopy(event))

    def intent(self, now_ns):
        values = np.zeros(7)
        if self.stopped:
            reason = "stop_latched"
        elif self.last_received is None or now_ns-self.last_received > self.input_timeout_ns:
            self.held.clear()
            reason = "input_timeout"
        elif self.deadman_key not in self.held:
            reason = "deadman_released"
        else:
            for key in sorted(self.held):
                if key in self.bindings:
                    values += self.bindings[key]
            if np.max(np.abs(values)) > 1:
                raise ValueError("Simultaneous keys exceed normalized range; no silent clipping")
            reason = "active" if np.any(values) else "neutral"
        return values, reason
