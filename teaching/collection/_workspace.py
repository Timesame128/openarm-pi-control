"""Keep legacy Dora module names bound to their single implementation in src/."""
from importlib import import_module
from pathlib import Path
from runpy import run_module
import sys

# The standalone policy and the teaching SDK both contain openarm_control.
# Keep the SDK ahead of the policy package in the teaching environment.
src = str(Path(__file__).resolve().parents[2] / "src")
if src not in sys.path:
    sys.path.append(src)


def redirect(name, implementation):
    if name == "__main__":
        run_module(implementation, run_name="__main__", alter_sys=True)
    else:
        sys.modules[name] = import_module(implementation)
