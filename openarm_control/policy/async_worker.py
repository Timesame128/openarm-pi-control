"""复用冻结 policy_worker 的异步 stdio；主循环不等待网络 readline。"""
import json
from pathlib import Path
import queue
import subprocess
import threading

from openarm_control.policy.ingress import verify_model


class AsyncWorker:
    def __init__(self, command, stderr_path):
        self.messages = queue.Queue(maxsize=1)
        self.ready = threading.Event()
        self.error = None
        self.inflight = False
        self.closing = False
        self.metadata = None
        self.log = Path(stderr_path).open('x', encoding='utf-8')
        try:
            self.process = subprocess.Popen(command, stdin=subprocess.PIPE,
                stdout=subprocess.PIPE, stderr=self.log, text=True, encoding='utf-8',
                bufsize=1, creationflags=getattr(subprocess, 'CREATE_NO_WINDOW', 0))
        except Exception:
            self.log.close()
            raise
        self.thread = threading.Thread(target=self._receive, daemon=True)
        self.thread.start()

    def _receive(self):
        try:
            first = self.process.stdout.readline()
            message = json.loads(first)
            if message.get('event') != 'ready':
                raise ValueError('Policy worker did not complete handshake: ' + str(message))
            verify_model(message.get('metadata'))
            self.metadata = message['metadata']
            self.ready.set()
            for line in self.process.stdout:
                message = json.loads(line)
                if 'error' in message:
                    raise RuntimeError('Policy worker: ' + str(message['error']))
                self.messages.put_nowait(message)
            if not self.closing:
                raise RuntimeError('Policy worker exited unexpectedly')
        except Exception as exc:
            if not self.closing:
                self.error = repr(exc)

    def send(self, request):
        if self.error or not self.ready.is_set() or self.inflight:
            raise RuntimeError('Worker unavailable, unready, or busy')
        self.inflight = True
        self.process.stdin.write(json.dumps(request, ensure_ascii=False)+'\n')
        self.process.stdin.flush()

    def poll(self):
        if self.error:
            raise RuntimeError(self.error)
        try:
            response = self.messages.get_nowait()
        except queue.Empty:
            return None
        self.inflight = False
        return response

    def close(self):
        self.closing = True
        try:
            try:
                self.process.stdin.close()
            except (BrokenPipeError, OSError):
                pass
            try:
                self.process.wait(timeout=1.)
            except subprocess.TimeoutExpired:
                self.process.terminate()
                try:
                    self.process.wait(timeout=2.)
                except subprocess.TimeoutExpired:
                    self.process.kill()
                    self.process.wait(timeout=2.)
        finally:
            self.thread.join(timeout=1.)
            self.process.stdout.close()
            self.log.close()
