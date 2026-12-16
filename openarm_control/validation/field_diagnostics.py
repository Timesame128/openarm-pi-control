"""Original field diagnostics from the project's pinned Ubuntu source tree."""
import argparse
import importlib
import importlib.util
import json
import os
from pathlib import Path
import sys
from types import SimpleNamespace

from openarm_control.paths import CONFIG_ROOT, REPO_ROOT

FIELD_COMMANDS = {
    "replay-ingress": "Replay timestamped observations and model responses",
    "shadow-stream": "Send saved observations through the inference worker",
    "shadow-cameras": "Run shadow inference with camera and owner feedback",
    "replay-reference": "Reconstruct references from a recorded control timeline",
    "replay-controller": "Check recorded controller and SDK output without CAN",
    "build-execution-records": "Index observation, prediction and dispatch records",
    "trace-action": "Trace one action in an existing record",
    "verify-runtime-offline": "Test runtime lifecycle with simulated devices",
    "verify-native-software": "Test the native adapter with simulated I/O",
    "verify-task-runtime-offline": "Test a prepared task without device access",
    "verify-scoped-runtime-offline": "Test reviewed runtime scope and return",
    "review-p1-offline": "Review the recorded model, load and swept geometry",
    "shadow-native-cameras": "Capture live observations for shadow inference",
}

# These implementations already have first-class modules in the maintained package.
_REPLACEMENTS = {
    "replay-ingress": ("shadow_pipeline", "openarm_control.policy.shadow_pipeline"),
    "shadow-stream": ("shadow_pipeline", "openarm_control.policy.shadow_pipeline"),
    "shadow-cameras": ("camera_source", "openarm_control.sensing.camera_source"),
    "build-execution-records": ("execution_records", "openarm_control.recording.execution_records"),
    "trace-action": ("execution_records", "openarm_control.recording.execution_records"),
}

TREE_ID = "8f20d2de172d766c2ef574c375578957fe6ea6b1"


def default_policy_manifest():
    configured = os.environ.get("OPENARM_POLICY_MANIFEST")
    if configured:
        return Path(configured)
    installed = REPO_ROOT / "runtime/pi-control/baseline_manifest.json"
    return installed if installed.is_file() else CONFIG_ROOT / "baseline_manifest.json"


def field_manifest(value):
    """Map the two original field manifest paths only when all bindings match."""
    requested = Path(value)
    target = default_policy_manifest()
    installed = REPO_ROOT / "runtime/pi-control/baseline_manifest.json"
    if target.resolve() != installed.resolve():
        return requested
    if requested.resolve() == installed.resolve():
        return installed
    canonical = CONFIG_ROOT / "baseline_manifest.json"
    original = json.loads(canonical.read_bytes())
    site_copy = Path(original["robot_root"]) / "pi_left_continuous_policy/baseline_manifest.json"
    archived = Path(original["robot_root"]) / "旧文件/原部署/pi_left_continuous_policy/baseline_manifest.json"
    if requested.resolve() not in (canonical.resolve(), site_copy.resolve(), archived.resolve()):
        return requested
    try:
        # Old command lines used these names for the exact checked-in baseline.
        source = requested if requested.exists() else canonical
        if json.loads(source.read_bytes()) != original:
            raise argparse.ArgumentTypeError(f"Field manifest differs from the repository manifest: {requested}")
        expected = dict(original, robot_root=str(REPO_ROOT / "vendor/frozen_robot"))
        if json.loads(installed.read_bytes()) != expected:
            raise argparse.ArgumentTypeError(f"Installed field manifest bindings differ: {installed}")
    except (OSError, ValueError) as exc:
        raise argparse.ArgumentTypeError(f"Cannot read field manifest: {exc}") from exc
    return installed


class _FieldParser(argparse.ArgumentParser):
    def add_argument(self, *flags, **options):
        if "--manifest" in flags:
            options.update(type=field_manifest, default=default_policy_manifest())
        return super().add_argument(*flags, **options)

    def parse_args(self, *args, **kwargs):
        result = super().parse_args(*args, **kwargs)
        diagnostics = REPO_ROOT / "runtime/field-diagnostics" / TREE_ID
        fixtures = []
        if result.command in ("verify-runtime-offline", "verify-native-software"):
            fixtures.append(diagnostics / "evidence/step_03_final.json")
        if result.command == "verify-native-software":
            fixtures.extend(result.manifest.parent / "runs" / name for name in (
                "p0_4b_verified_20261028_v3/nominal/runtime_events.jsonl",
                "p0_5_final_20261027T151713Z_da3c73/historical_replay/encoded_vectors.jsonl",
            ))
        if result.command in ("verify-task-runtime-offline", "verify-scoped-runtime-offline"):
            fixtures.append(diagnostics / "runs/p1_review_20261028_v4/summary.json")
        if result.command == "review-p1-offline":
            try:
                root = Path(json.loads(result.manifest.read_bytes())["robot_root"])
            except (OSError, ValueError, KeyError, TypeError) as exc:
                self.error(f"Cannot read robot_root from {result.manifest}: {exc}")
            fixtures.append(root / "pi_left_policy_reconnect_20261027_i_58dtph"
                            / "mission_20261027T013014Z_b4d3b4/feedback_and_commands.jsonl")
        missing = [str(path) for path in fixtures if not path.is_file()]
        if missing:
            self.error(f"{result.command} 需要以下历史实验输入，当前未安装：\n" + "\n".join(missing))
        if result.command == "verify-task-runtime-offline" and result.preparation.is_file():
            # Original flat and current packaged preparations bind different source paths.
            try:
                proof = json.loads(result.preparation.read_bytes())
            except (OSError, ValueError, UnicodeError):
                proof = {}
            bindings = proof.get("source_sha256") if isinstance(proof, dict) else None
            if isinstance(bindings, dict) and "runtime/active_runtime.py" in bindings:
                sys.modules["active_runtime"] = importlib.import_module("openarm_control.runtime.active_runtime")
        return result


def run_field_command(command):
    """Keep the original field argument parser and use its packaged diagnostic code."""
    directory = REPO_ROOT / "runtime" / "field-diagnostics" / TREE_ID
    entry = directory / "main.py"
    if not entry.is_file():
        raise SystemExit("Install the field diagnostics with python3 tools/install_field_diagnostics.py")
    spec = importlib.util.spec_from_file_location("_openarm_field_cli", entry)
    cli = importlib.util.module_from_spec(spec)
    sys.path.insert(0, str(directory))
    spec.loader.exec_module(cli)
    cli.argparse = SimpleNamespace(ArgumentParser=_FieldParser)
    if command in _REPLACEMENTS:
        alias, module = _REPLACEMENTS[command]
        sys.modules[alias] = importlib.import_module(module)
    return cli.main()
