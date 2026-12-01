"""按 P0.1 清单加载纯软件缓冲，保持历史代码原样。"""
import hashlib
import importlib.util
import json
from pathlib import Path
import sys


def load_buffer(manifest_path=None):
    manifest_path = Path(manifest_path or Path(__file__).with_name('baseline_manifest.json'))
    m = json.loads(manifest_path.read_text(encoding='utf-8'))
    relative = m['rolling_buffer_directory'] + '/rolling_shadow.py'
    expected = m['file_sha256'][relative]
    candidates = [Path(m['robot_root'])/relative,
                  Path(__file__).parent.parent/'pi_left_native_policy_audit_20261027/rolling_shadow.py']
    source = next((p for p in candidates if p.is_file()), None)
    if source is None or hashlib.sha256(source.read_bytes()).hexdigest() != expected:
        raise ValueError('Frozen rolling buffer is missing or changed')
    # 仅加载已绑定哈希的纯软件模块，绝不导入历史 Mission/SDK。
    name = 'pi05_frozen_buffer_' + expected
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, source)
        module = importlib.util.module_from_spec(spec)
        sys.modules[name] = module  # dataclass 需要已登记的模块身份。
        try:
            spec.loader.exec_module(module)
        except Exception:
            del sys.modules[name]
            raise
    return sys.modules[name]
