"""Drive the single left-arm owner from the host monotonic clock."""
import time


PERIOD_NS = 20_000_000


def control_events(node):
    """Deliver pending commands before each tick, without waiting on a Dora timer."""
    deadline = time.monotonic_ns() + PERIOD_NS
    while True:
        remaining = deadline - time.monotonic_ns()
        if remaining > 0:
            time.sleep(remaining / 1_000_000_000)

        events = node.drain()
        if events is None or any(event["type"] == "STOP" for event in events):
            return
        for event in events:
            if event["type"] == "INPUT" and event["id"] in ("command", "record_result"):
                yield event
        yield {"type": "INPUT", "id": "tick", "metadata": {}}

        # Keep the normal grid. After an overrun, leave a full period instead of
        # replaying missed ticks. Only the driver updates the dispatch heartbeat.
        deadline += PERIOD_NS
        now = time.monotonic_ns()
        if deadline <= now:
            deadline = now + PERIOD_NS
