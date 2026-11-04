"""Repository resources, independent of the caller's working directory."""
from pathlib import Path
PACKAGE_ROOT = Path(__file__).resolve().parent
REPO_ROOT = PACKAGE_ROOT.parents[1]
CONFIG_ROOT = REPO_ROOT / 'config'
VENDOR_ROOT = REPO_ROOT / 'vendor' / 'frozen_robot'
