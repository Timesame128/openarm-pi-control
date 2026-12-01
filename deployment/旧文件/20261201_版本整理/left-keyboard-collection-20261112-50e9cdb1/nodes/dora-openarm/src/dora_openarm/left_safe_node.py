"""Explicit Dora routing for the native left-only profile."""
from .left_reply_audit import SafetyFault


class NativeLeftSession:
    """Small message router, also exercised without Dora or hardware."""

    def __init__(self, factory, emit):
        self.factory = factory
        self.emit = emit
        self.arm = None
        self.start_seen = False
        self._last_phase = None
        self.emit("session", {"start_epoch": "", "phase": "idle", "detail": "",
                              "captured_qpos": [], "captured_sample_time_ns": 0}, {})

    def finished_detail(self):
        return "Returned to captured start; still holding, load-safe handoff required"

    def session(self):
        if self.arm is None:
            return
        phase = self.arm.phase
        if phase == self._last_phase:
            return
        self._last_phase = phase
        self.emit("session", {
            "start_epoch": self.arm.epoch,
            "phase": phase,
            "captured_qpos": ([] if self.arm.start_qpos is None
                              else self.arm.start_qpos.tolist()),
            "captured_sample_time_ns": self.arm.captured_sample_time_ns,
            "detail": (self.arm.failure or
                       (self.finished_detail() if phase == "finished" else "")),
        }, {"start_epoch": self.arm.epoch})

    def observation(self, kind):
        if self.arm is None or self.arm.phase not in ("active", "returning", "finished"):
            return
        state = self.arm.fetch_state(refresh=False)
        stamp = self.arm.sample.sample_time_ns
        metadata = {"start_epoch": self.arm.epoch, "sample_time_ns": stamp,
                    "observation_timestamp": stamp}
        self.emit(kind, state, metadata)

    def handle(self, event_id, value=None, metadata=None):
        metadata = metadata or {}
        try:
            if event_id == "command":
                if value == "start":
                    if self.start_seen:
                        raise SafetyFault("This native process permits only one start")
                    self.start_seen = True
                    self.arm = self.factory()
                    self.arm.start()
                    self.session()  # active epoch precedes the first position
                    self.observation("position")
                elif value in ("stop", "abort") and self.arm is not None:
                    self.arm.abort("Operator abort; no return or disable attempted")
                elif value != "start":
                    raise SafetyFault("Unknown or inapplicable command")
            elif event_id == "finish_return":
                if value is not True or self.arm is None:
                    raise SafetyFault("Finish requires active session and Boolean true")
                self.arm.finish_return(metadata.get("start_epoch"))
            elif event_id == "move_position":
                if self.arm is None:
                    raise SafetyFault("Motion before explicit start")
                accepted = self.arm.send_position(value, start_epoch=metadata.get("start_epoch"),
                                                  command_seq=metadata.get("command_seq"),
                                                  command_time_ns=metadata.get("command_time_ns"),
                                                  sample_time_ns=metadata.get("sample_time_ns"))
                self.session()
                return accepted
            elif event_id == "tick" and self.arm is not None:
                self.arm.tick()
            elif event_id == "request_position":
                self.observation("position")
            elif event_id == "request_state":
                self.observation("state")
            # INPUT_CLOSED is not a finish/disable request. Timer remains active.
            self.session()
        except Exception as exc:
            if self.arm is not None:
                self.arm.abort(str(exc))
                self.session()
            else:
                self.emit("session", {"start_epoch": "", "phase": "aborted",
                                      "detail": str(exc), "captured_qpos": [],
                                      "captured_sample_time_ns": 0}, {})
            # Latch and remain in the event loop; never reconstruct or auto-retry.

    def cleanup(self):
        if self.arm is None:
            return True
        self.arm.abort("Dora event loop ended; physical stop unconfirmed")
        result = self.arm.close()
        self.session()
        return result


def run(args):
    """Require explicit current authorization and commissioning before CAN opens."""
    import openarm_driver
    config = openarm_driver.Config(args.config)
    settings = config._config.get("left_safe", {})
    if (args.side != "left" or args.can_interface != "can1"
            or args.start_on_startup or args.gravity_compensation or args.gravity_dry_run):
        raise SafetyFault("left-safe requires explicit left/can1, manual start, qualified support")
    if not args.left_hardware_authorized or settings.get("hardware_enabled") is not True:
        raise SafetyFault("Hardware entry blocked before CAN: current field authorization and "
                          "left_safe.hardware_enabled are both required")
    if settings.get("calibration_verified") is not True:
        raise SafetyFault("Hardware entry blocked: current left offsets/limits "
                          "and physical workspace have not been verified")
    plan_data = settings.get("support_plan")
    if not isinstance(plan_data, dict):
        raise SafetyFault("Hardware entry blocked: calibrated offsets, loaded-pose support "
                          "and fault handoff plan are not commissioned")
    from .left_safe_driver import NativeLeftDriver, SupportPlan
    plan = SupportPlan(**plan_data)
    plan.validate(config)

    import dora
    import pyarrow as pa
    from .main import build_qpos_output, build_state_output, extract_values
    node = dora.Node()

    def emit(kind, value, metadata):
        if kind == "session":
            array = pa.array([value], type=pa.struct([
                ("start_epoch", pa.string()), ("phase", pa.string()),
                ("detail", pa.string()), ("captured_qpos", pa.list_(pa.float64())),
                ("captured_sample_time_ns", pa.int64())]))
        elif kind == "position":
            array = build_qpos_output(value["qpos"])
        else:
            array = build_state_output(value, (["ENABLED"] * 8, {}))
        node.send_output(kind, array, metadata)

    session = NativeLeftSession(
        lambda: NativeLeftDriver(config, hardware_authorized=True, support_plan=plan), emit)
    try:
        for event in node:
            if event["type"] != "INPUT":
                continue
            key = event["id"]
            value = event.get("value")
            if key in ("command", "finish_return"):
                value = value[0].as_py()
            elif key == "move_position":
                value = extract_values(value, "qpos")
            session.handle(key, value, event.get("metadata"))
    finally:
        if not session.cleanup():
            print("STOP_UNCONFIRMED: no disable/return on exit; physical load-safe "
                  "support or emergency-stop intervention is required.", flush=True)
