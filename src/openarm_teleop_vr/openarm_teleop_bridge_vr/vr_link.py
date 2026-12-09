"""Common controller state and the optional loopback WebXR transport."""
import asyncio
import os
from pathlib import Path
import threading
import time

from fastapi import FastAPI, Response, WebSocket, WebSocketDisconnect
from starlette.middleware.trustedhost import TrustedHostMiddleware
import uvicorn

from openarm_motor_manager.config.left import VR_FAST_PERCENT, VR_SLOW_PERCENT
from openarm_teleop_vr.openarm_teleop_vr.vr_pose import FRAME_NS, Sample

PORT = 8765
URL = f"http://127.0.0.1:{PORT}"


def make_link(hand, preview=False):
    source = os.environ.get("OPENARM_VR_INPUT", "pico")
    if source == "pico":
        from openarm_teleop_vr.openarm_teleop_bridge_vr.pico_udp import PicoLink
        return PicoLink(hand, os.environ["OPENARM_PICO_SOURCE"], preview=preview)
    if source != "webxr":
        raise ValueError("未知 VR 输入")
    return Link(hand, preview=preview)


def selected_sides(mode):
    if mode == "both":
        return ("left", "right")
    if mode not in ("left", "right"):
        raise ValueError("Expected left, right or both")
    return (mode,)


class Link:
    instructions = f"头显浏览器打开 {URL}"

    def __init__(self, hand, preview=False):
        if not preview and hand != "left":
            raise ValueError("左臂现场示教仅接收左手柄")
        self.hand = hand
        self.preview_lines = {}
        self.preview = preview
        self.status = "预览 · 未连接电机" if preview else "等待现场使能"
        self.recording = False
        self.frames = {}
        self.sides = selected_sides(hand)
        self.samples = {}
        self.generation = dict.fromkeys(self.sides, 0)
        self.connected = False
        self.speed_percent = VR_SLOW_PERCENT
        self._right_a = None
        self._last_frame_ns = 0

    def lost(self):
        self.samples = {}
        self.speed_percent = VR_SLOW_PERCENT
        self._right_a = None
        self._last_frame_ns = 0
        for side in self.sides:
            self.generation[side] += 1

    def read(self, side):
        sample = self.samples.get(side)
        if sample is not None and 0 <= time.monotonic_ns() - sample.sent_ns <= FRAME_NS:
            return sample
        return None

    def accept(self, row, sent_ns):
        hands = row.get("hands") if isinstance(row, dict) else None
        if not isinstance(hands, dict) or not 0 <= time.monotonic_ns() - sent_ns <= FRAME_NS:
            self.lost()
            return
        if sent_ns - self._last_frame_ns > FRAME_NS:
            self.lost()
        self._last_frame_ns = sent_ns
        fresh = {}
        for side in self.sides:
            item = hands.get(side)
            if not isinstance(item, dict) or item.get("hand") != side:
                continue
            try:
                fresh[side] = self.parse_sample(side, item, sent_ns)
            except (ValueError, TypeError, OverflowError):
                continue
        self.speed_button(row.get("right_a") if fresh else None)
        # Missing or invalid tracking clears just that arm. Never borrow the other hand.
        self.samples = fresh

    def parse_sample(self, side, item, sent_ns):
        previous = self.read(side)
        if previous is None or (previous.grip and item.get("grip") is False):
            self.generation[side] += 1
        return Sample.parse(item, sent_ns, self.generation[side])

    def speed_button(self, button):
        # Detect edges at the headset frame rate, including presses between IK updates.
        if type(button) is not bool:
            self.speed_percent = VR_SLOW_PERCENT
            self._right_a = None
        else:
            if button and self._right_a is False:
                self.speed_percent = (VR_FAST_PERCENT if self.speed_percent == VR_SLOW_PERCENT
                                      else VR_SLOW_PERCENT)
            self._right_a = button

    def app(self):
        app = FastAPI(docs_url=None, redoc_url=None, openapi_url=None)
        app.add_middleware(TrustedHostMiddleware, allowed_hosts=["127.0.0.1", "localhost"])
        headers = {"Cache-Control": "no-store", "X-Frame-Options": "DENY"}

        @app.get("/")
        async def index():
            html = (Path(__file__).resolve().parents[3] / "teaching/collection/vr.html").read_text(encoding="utf-8")
            return Response(html.replace("__HAND__", self.hand).replace(
                "__PREVIEW__", "true" if self.preview else "false"), media_type="text/html", headers=headers)

        @app.get("/camera/{name}")
        async def camera(name: str):
            frame = self.frames.get(name)
            if frame is None or not 0 <= time.time_ns() - frame[0] <= 300_000_000:
                return Response(status_code=204, headers=headers)
            return Response(frame[1], media_type="image/jpeg",
                            headers={**headers, "Cross-Origin-Resource-Policy": "same-origin"})

        @app.websocket("/input")
        async def controller(ws: WebSocket):
            origin = ws.headers.get("origin")
            host = ws.headers.get("host")
            if self.connected or origin not in (URL, f"http://localhost:{PORT}") or origin != f"http://{host}":
                await ws.close()
                return
            self.connected = True
            self.lost()
            try:
                await ws.accept()
                seq = 0
                while True:
                    # One outstanding request. A queued old frame cannot acquire a new deadline.
                    seq += 1
                    sent = time.monotonic_ns()
                    await ws.send_json(dict(seq=seq, status=self.status, recording=self.recording,
                                            preview_lines=self.preview_lines, speed_percent=self.speed_percent))
                    row = await asyncio.wait_for(ws.receive_json(), timeout=1.)
                    if not isinstance(row, dict) or type(row.get("seq")) is not int or row["seq"] != seq:
                        break
                    self.accept(row, sent)
            except (WebSocketDisconnect, asyncio.TimeoutError, ValueError, KeyError, OSError):
                pass
            finally:
                self.lost()
                self.connected = False
                try:
                    await ws.close()
                except (RuntimeError, OSError):
                    pass

        return app

    def server(self):
        return uvicorn.Server(uvicorn.Config(self.app(), host="127.0.0.1", port=PORT,
            access_log=False, log_level="warning", ws_max_size=2048, ws_max_queue=1))

    def start(self):
        server = self.server()
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        while thread.is_alive() and not server.started:
            time.sleep(.01)
        if not server.started:
            raise RuntimeError(f"无法启动 VR 接口，请检查 {URL} 是否被占用。")
        return server
