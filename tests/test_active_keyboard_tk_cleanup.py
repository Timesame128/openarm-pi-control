"""Tk lifecycle regressions. Fake windows and isolated, display-free Tcl only."""
from collections import deque
import gc
import importlib.util
import socket
import subprocess
import sys
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import weakref

from openarm_control.sensing.active_keyboard_input import TkKeyboardInput


PROFILE = {'deadman_key': ' '}


class Audit:
    def __init__(self, failure=None, script=None):
        self.failure = failure
        self.script = script
        self.refs = []
        self.finalized = []
        self.calls = []
        self.created = threading.Event()
        self.ticked = threading.Event()
        self.owner = None
        self.module = SimpleNamespace(Tk=self.root, Label=self.label, _default_root=None)

    def track(self, value, name):
        owner = threading.get_ident()
        self.refs.append((name, weakref.ref(value)))
        weakref.finalize(value, lambda: self.finalized.append((name, owner, threading.get_ident())))

    def call(self, name):
        self.calls.append((name, threading.get_ident()))
        if self.failure == name:
            raise RuntimeError('injected ' + name)

    def root(self):
        self.owner = threading.get_ident()
        self.call('create')
        root = FakeRoot(self)
        self.module._default_root = root
        self.created.set()
        return root

    def label(self, root, **_kwargs):
        self.call('label')
        return FakeLabel(root, self)


class FakeInterpreter:
    def __init__(self, audit):
        self.commands = {}
        audit.track(self, 'interpreter')


class FakeLabel:
    def __init__(self, root, audit):
        self.master = root
        self.tk = root.tk
        self.audit = audit
        root.children['label'] = self
        audit.track(self, 'label')

    def pack(self):
        self.audit.call('pack')

    def config(self, **_kwargs):
        self.audit.call('display')
        self.audit.ticked.set()

    def destroy(self):
        self.audit.call('label_destroy')
        self.master.children.pop('label', None)


class FakeRoot:
    def __init__(self, audit):
        self.audit = audit
        self.tk = FakeInterpreter(audit)
        self.children = {}
        self.bindings = {}
        self.protocols = {}
        self.timers = deque()
        self.serial = 0
        self.quitting = False
        audit.track(self, 'root')

    def register(self, callback):
        self.serial += 1
        command = str(self.serial)
        # Like Tcl commands, the callback registration owns the widget too.
        self.tk.commands[command] = (callback, self)
        return command

    def title(self, _text):
        self.audit.call('title')

    def protocol(self, name, callback):
        self.audit.call('protocol')
        self.protocols[name] = self.register(callback)

    def bind(self, name, callback):
        self.audit.call('bind')
        self.bindings[name] = self.register(callback)

    def after(self, _delay, callback):
        self.audit.call('after')
        command = self.register(callback)
        self.timers.append(command)
        return command

    def after_idle(self, callback):
        return self.after(0, callback)

    def after_cancel(self, command):
        self.audit.call('cancel')
        self.tk.commands.pop(command, None)

    def focus_get(self):
        self.audit.call('focus')
        return self

    def event(self, sequence, keysym='', char=''):
        self.tk.commands[self.bindings[sequence]][0](SimpleNamespace(keysym=keysym, char=char))

    def mainloop(self):
        self.audit.call('mainloop')
        if self.audit.failure == 'unexpected_exit':
            return
        if self.audit.script is not None:
            self.audit.script(self)
        deadline = time.monotonic() + 3.
        while not self.quitting:
            if time.monotonic() >= deadline:
                raise RuntimeError('fake mainloop timed out')
            if self.timers:
                command = self.tk.commands.pop(self.timers.popleft(), None)
                if command is not None:
                    try:
                        command[0]()
                    except Exception as exc:
                        self.report_callback_exception(type(exc), exc, exc.__traceback__)
            time.sleep(.001)

    def quit(self):
        self.audit.call('quit')
        self.quitting = True

    def destroy(self):
        self.audit.call('destroy')
        for child in list(self.children.values()):
            child.destroy()
        self.tk.commands.clear()
        self.audit.module._default_root = None


class TkCleanupTests(unittest.TestCase):
    def setUp(self):
        self.was_enabled = gc.isenabled()
        gc.disable()
        self.no_socket = patch.object(socket, 'socket', side_effect=AssertionError('No device/network'))
        self.no_socket.start()

    def tearDown(self):
        self.no_socket.stop()
        if self.was_enabled:
            gc.enable()

    def assert_disposed(self, audit, source):
        self.assertFalse(source.thread.is_alive())
        self.assertFalse(gc.isenabled())
        self.assertTrue(all(ref() is None for _, ref in audit.refs),
                        [name for name, ref in audit.refs if ref() is not None])
        self.assertEqual(len(audit.finalized), len(audit.refs))
        self.assertTrue(all(owner == finalizer == audit.owner for _, owner, finalizer in audit.finalized))
        self.assertTrue(all(thread == audit.owner for _, thread in audit.calls))
        self.assertIsNone(audit.module._default_root)

    def test_repeated_normal_close_disposes_without_gc(self):
        for _ in range(10):
            audit = Audit()
            source = TkKeyboardInput(PROFILE)
            with patch.dict(sys.modules, tkinter=audit.module):
                source.start()
                self.assertTrue(audit.ticked.wait(2.))
                source.close()
                source.close()  # Idempotent: no additional Tk calls.
            self.assertIsNone(source.fault())
            self.assertEqual([name for name, _ in audit.calls].count('destroy'), 1)
            self.assert_disposed(audit, source)

    def test_ready_waits_for_first_successful_display(self):
        before_tick = []
        audit = Audit(script=lambda root: before_tick.append(source.ready.is_set()))
        source = TkKeyboardInput(PROFILE)
        with patch.dict(sys.modules, tkinter=audit.module):
            source.start()
            self.assertTrue(source.ready.wait(2.))
            self.assertEqual(before_tick, [False])
            self.assertTrue(audit.ticked.is_set())
            source.close()
        self.assert_disposed(audit, source)

    def test_closed_before_start_disposes_on_owner(self):
        audit = Audit()
        source = TkKeyboardInput(PROFILE)
        source.close()
        with patch.dict(sys.modules, tkinter=audit.module):
            source.start()
            source.thread.join(2.)
            source.close()
        self.assertTrue(source.ready.is_set())
        self.assert_disposed(audit, source)

    def test_setup_and_mainloop_failures_dispose_without_gc(self):
        for failure in ('create', 'label', 'pack', 'title', 'protocol', 'bind', 'after', 'mainloop', 'unexpected_exit'):
            with self.subTest(failure=failure):
                audit = Audit(failure)
                source = TkKeyboardInput(PROFILE)
                with patch.dict(sys.modules, tkinter=audit.module):
                    source.start()
                    source.thread.join(2.)
                    with self.assertRaisesRegex(RuntimeError, 'Keyboard UI failed'):
                        source.close()
                self.assertTrue(source.ready.is_set())
                expected = 'exited unexpectedly' if failure == 'unexpected_exit' else 'injected ' + failure
                self.assertIn(expected, source.fault())
                self.assert_disposed(audit, source)

    def test_callback_fault_quits_and_never_saves_global_traceback(self):
        previous = {name: getattr(sys, name, None) for name in ('last_type', 'last_value', 'last_traceback')}
        for failure in ('display', 'focus'):
            with self.subTest(failure=failure):
                audit = Audit(failure)
                source = TkKeyboardInput(PROFILE)
                with patch.dict(sys.modules, tkinter=audit.module):
                    source.start()
                    source.thread.join(2.)
                    with self.assertRaisesRegex(RuntimeError, 'injected ' + failure):
                        source.close()
                self.assert_disposed(audit, source)
        self.assertEqual(previous, {name: getattr(sys, name, None) for name in previous})

    def test_destroy_failures_release_interpreter_and_are_reported(self):
        for failure in ('destroy', 'label_destroy'):
            with self.subTest(failure=failure):
                audit = Audit(failure)
                source = TkKeyboardInput(PROFILE)
                with patch.dict(sys.modules, tkinter=audit.module):
                    source.start()
                    self.assertTrue(audit.ticked.wait(2.))
                    with self.assertRaisesRegex(RuntimeError, 'cleanup failed.*injected ' + failure):
                        source.close()
                self.assert_disposed(audit, source)

    def test_pending_release_and_x11_repeat_keep_epoch_semantics(self):
        def script(root):
            root.event('<KeyPress>', 'space')
            root.event('<KeyPress>', 'w', 'w')
            root.event('<KeyRelease>', 'w', 'w')
            root.event('<KeyPress>', 'w', 'w')  # Synthetic repeat cancels release.
            source.reset(2, 'new epoch')
            root.event('<KeyPress>', 'w', 'w')  # Held key still cannot re-arm.
            root.event('<KeyRelease>', 'w', 'w')  # Left pending during close.
            source.closed.set()
        audit = Audit(script=script)
        source = TkKeyboardInput(PROFILE, clock_ns=lambda: 100)
        source.reset(1, 'ready')
        with patch.dict(sys.modules, tkinter=audit.module):
            source.start()
            source.thread.join(2.)
            source.close()
        items = list(source.queue.queue)
        self.assertEqual([(i['source_epoch'], i['event']['kind'], i['event']['key']) for i in items],
                         [(1, 'key_down', ' '), (1, 'key_down', 'w')])
        self.assertEqual(source.physical, {' ', 'w'})
        self.assert_disposed(audit, source)

    def test_finish_is_latched_without_destroy_until_close(self):
        def script(root):
            root.tk.commands[root.protocols['WM_DELETE_WINDOW']][0]()
        audit = Audit(script=script)
        source = TkKeyboardInput(PROFILE)
        with patch.dict(sys.modules, tkinter=audit.module):
            source.start()
            self.assertTrue(audit.ticked.wait(2.))
            self.assertTrue(source.finish.is_set())
            self.assertFalse(source.closed.is_set())
            self.assertNotIn('destroy', [name for name, _ in audit.calls])
            source.close()
        self.assert_disposed(audit, source)

    @unittest.skipUnless(importlib.util.find_spec('tkinter'), 'tkinter unavailable')
    def test_real_tcl_without_display_in_isolated_subprocess(self):
        script = r'''
import gc, socket, threading, time, tkinter, weakref
from unittest.mock import patch
from openarm_control.sensing.active_keyboard_input import TkKeyboardInput
refs, finalized = [], []
class Root(tkinter.Tk):
    def __init__(self):
        super().__init__(useTk=False)  # Tcl only: never load Tk or open a window.
        self.done = False
        owner = threading.get_ident()
        refs.append(weakref.ref(self))
        weakref.finalize(self, lambda: finalized.append((owner, threading.get_ident())))
    def title(self, *args): pass
    def protocol(self, name, callback): self._register(callback)
    def bind(self, name, callback): self._register(callback)
    def focus_get(self): return self
    def quit(self): self.done = True
    def mainloop(self):
        while not self.done:
            self.tk.call('update')
            time.sleep(.001)
    def destroy(self): tkinter.Misc.destroy(self)
def factory(): return Root(), lambda text: None
gc.disable()
with patch.object(socket, 'socket', side_effect=AssertionError('No devices')):
    for _ in range(20):
        source = TkKeyboardInput({'deadman_key': ' '}, tk_factory=factory)
        source.start()
        assert source.ready.wait(3.)
        source.close()
        assert not source.thread.is_alive()
        assert all(ref() is None for ref in refs), 'Tcl root retained after join'
assert len(finalized) == 20
assert all(owner == finalizer for owner, finalizer in finalized)
assert not gc.isenabled()
gc.enable()
gc.collect()  # This main-thread collection must not release any Tk interpreter.
print('20 headless Tcl sessions disposed on creator thread')
'''
        result = subprocess.run([sys.executable, '-B', '-X', 'utf8', '-c', script],
                                capture_output=True, text=True, timeout=20.)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.assertIn('20 headless Tcl sessions', result.stdout)


if __name__ == '__main__':
    unittest.main()
