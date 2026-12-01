"""Move cyclic GC outside the bounded hardware-control/cleanup window."""
from contextlib import contextmanager
import gc


@contextmanager
def memory_window():
    previously_enabled=gc.isenabled()
    if previously_enabled:
        gc.collect();gc.disable()
    try:yield
    finally:
        if previously_enabled:gc.enable()
