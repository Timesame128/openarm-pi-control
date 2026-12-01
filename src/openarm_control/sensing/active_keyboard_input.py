"""Bounded, robot-host input mailbox and focused Tk producer. No robot I/O."""
import queue
import threading
import time

from openarm_control.compat.dora_collection import CARTESIAN_KEY_MAP
from openarm_control.recording.demonstrations import CLOCK


class LocalKeyboardInput:
    """Receipt stamps are made here, never restamped by the control consumer.

    Physical held keys survive an epoch change, so autorepeat cannot re-arm
    them. Every pause requires release and a new down edge in the new epoch.
    """
    def __init__(self, profile, *, clock_ns=time.time_ns, capacity=128):
        self.profile = profile
        self.clock = clock_ns
        self.queue = queue.Queue(maxsize=capacity)
        self.epoch = 0
        self.sequence = 0
        self.physical = set()
        self.error = None
        self.finish = threading.Event()
        self.finish_receipt_ns = None
        self.finish_logged = False
        self.closed = threading.Event()
        self.ready = threading.Event()
        self.status = 'Preparing while disabled. Input is parked.'

    def reset(self, epoch, status):
        # Atomic scalar publication, no producer-owned lock on the control
        # thread. Queued old epochs are explicitly discarded by the consumer.
        self.epoch = epoch
        self.status = status

    def receive(self, kind, key=None, *, received_ns=None):
        # Called only in the robot-host producer, never by a remote sender.
        if not self.closed.is_set():
            epoch = self.epoch
            stamp = self.clock()
            raw_stamp = stamp if received_ns is None else received_ns
            if type(raw_stamp) is not int or not 0 <= raw_stamp <= stamp:
                self.error = 'Invalid keyboard raw receipt timestamp'
                return
            if kind == 'stop':
                if self.finish_receipt_ns is None:
                    self.finish_receipt_ns = raw_stamp
                self.finish.set()
                self.status = 'Finish requested: input disabled; returning to the prepared start when ready.'
            if kind == 'key_down':
                if key in self.physical:
                    return  # includes OS autorepeat
                self.physical.add(key)
            elif kind == 'key_up':
                self.physical.discard(key)
            self.sequence += 1
            event = dict(event_id=str(self.sequence), received_ns=stamp,
                         clock_domain=CLOCK, kind=kind, key=key)
            if epoch == 0 or self.finish.is_set():
                return  # startup/ramp inputs cannot be replayed
            try:
                self.queue.put_nowait(dict(source_epoch=epoch, event=event, raw_received_ns=raw_stamp))
            except queue.Full:
                self.error = 'Keyboard input queue overflow; no events may be replayed'

    def start(self):
        """Fake producers override this; the real implementation is below."""
        self.ready.set()

    def fault(self):
        return self.error

    def close(self):
        self.closed.set()


class TkKeyboardInput(LocalKeyboardInput):
    def __init__(self, profile, *, clock_ns=time.time_ns, tk_factory=None):
        super().__init__(profile, clock_ns=clock_ns)
        self.tk_factory = tk_factory
        self.thread = None

    def start(self):
        self.thread = threading.Thread(target=self._run, name='active-keyboard-tk', daemon=True)
        self.thread.start()

    def _run(self):
        # These cells are captured by Tk callbacks. In particular, tick captures
        # itself, so returning from this frame is not sufficient when GC is
        # disabled by the runtime. Never leave Tk disposal to another thread.
        tk = root = label = display = edge = tick = callback_error = None
        try:
            if self.tk_factory is None:
                import tkinter as tk
                root = tk.Tk()
                label = tk.Label(root, text='', padx=24, pady=20, justify='left')
                label.pack()
                display = lambda text: label.config(text=text)
            else:
                root, display = self.tk_factory()
            def callback_error(_kind, value, _traceback):
                # Tk's default handler saves sys.last_traceback, which can keep
                # widgets/interpreters alive until GC runs on the control thread.
                self.error = self.error or repr(value)
                root.quit()

            root.report_callback_exception = callback_error
            root.title('Active arm keyboard | gripper held | finish returns to start')
            root.protocol('WM_DELETE_WINDOW', lambda: self.receive('stop'))
            accepted = set(CARTESIAN_KEY_MAP) | {self.profile['deadman_key']}
            pending_releases = {}

            def edge(event, kind):
                if event.keysym == 'Escape':
                    if kind == 'key_down':
                        self.receive('stop')
                    return
                key = ' ' if event.keysym == 'space' else (getattr(event, 'char', '') or event.keysym)
                if key in accepted:
                    if kind == 'key_down':
                        pending = pending_releases.pop(key, None)
                        if pending is not None:
                            root.after_cancel(pending)
                            return  # X11 synthetic release/press autorepeat
                        self.receive(kind, key)
                    elif key not in pending_releases:
                        received = self.clock()
                        def released(key=key, received=received):
                            pending_releases.pop(key, None)
                            self.receive('key_up', key, received_ns=received)
                        pending_releases[key] = root.after_idle(released)

            root.bind('<KeyPress>', lambda event: edge(event, 'key_down'))
            root.bind('<KeyRelease>', lambda event: edge(event, 'key_up'))
            root.bind('<FocusOut>', lambda _event: self.receive('focus_lost'))

            def tick():
                if self.closed.is_set():
                    root.quit()
                    return
                if root.focus_get() is not None:
                    self.receive('heartbeat')
                display(self.status + '\nW/S X, A/D Y, R/F Z, J/L yaw. G/H are rejected.'
                        + '\nDeadman: ' + repr(self.profile['deadman_key'])
                        + '\nRelease all keys, then press deadman and a direction.'
                        + '\nEscape/Close FINISHES by RETURNING TO START; it is not an emergency stop.')
                root.after(20, tick)
                # Preflight must not overlap the first actual Tk/display work.
                self.ready.set()

            root.after(0, tick)
            root.mainloop()
            if not self.closed.is_set() and self.error is None:
                raise RuntimeError('Keyboard window exited unexpectedly')
        except Exception as exc:
            self.error = self.error or repr(exc)
            self.ready.set()
        finally:
            if root is not None:
                try:
                    root.destroy()
                except Exception as exc:
                    message = 'Keyboard UI cleanup failed: ' + repr(exc)
                    self.error = (self.error + '; ' + message) if self.error else message
                finally:
                    if tk is not None:
                        # Even a failed destroy must not leave a Tcl interpreter
                        # attached to a widget cycle or tkinter's default root.
                        if getattr(tk, '_default_root', None) is root:
                            tk._default_root = None
                        if label is not None:
                            label.master = None
                            label.tk = None
                        root.children.clear()
                        root.tk = None
            # Clear closure cells *here*, while still on the creator thread.
            # This also releases the display callable and any pending callbacks
            # holding edge/tick if setup, mainloop, or destruction failed.
            root = label = display = edge = tick = callback_error = None
            self.ready.set()  # Also release startup waiters after failure/close.

    def close(self):
        super().close()
        if self.thread is not None:
            self.thread.join(2.)
            if self.thread.is_alive():
                raise RuntimeError('Keyboard UI did not close')
        if self.error is not None:
            raise RuntimeError('Keyboard UI failed: ' + self.error)
