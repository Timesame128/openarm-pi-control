import argparse
import json
import os
import time
from pathlib import Path

import cv2
import pyarrow as pa
from dora import Node


WRIST_DEVICE = "/dev/v4l/by-id/usb-Arducam_Arducam_B0495__USB3_2.3MP_-video-index0"


def main_camera_device(sys_video=Path("/sys/class/video4linux")):
    if device := os.getenv("OPENARM_MAIN_CAPTURE_PATH"):
        return device
    # The 436's Depth and RGB interfaces share the same by-id index0 link.
    matches = []
    for node in sys_video.glob("video*"):
        interface = node / "device/interface"
        if not interface.is_file() or (node / "index").read_text().strip() != "0":
            continue
        name = " ".join(interface.read_text().split())
        if name == "Intel(R) RealSense(TM) Depth Camera 436 RGB":
            matches.append(f"/dev/{node.name}")
    if len(matches) != 1:
        raise RuntimeError(f"需要一台 RealSense 436 RGB 主相机，检测到 {len(matches)} 台。"
                           "请检查 USB 连接或指定 OPENARM_MAIN_CAPTURE_PATH。")
    return matches[0]


def main():
    parser = argparse.ArgumentParser(description="Record a native-resolution RGB camera through V4L2")
    parser.add_argument("--view", choices=("wrist_left", "main"), default="wrist_left")
    parser.add_argument("--factory-intrinsics", action="store_true")
    args = parser.parse_args()
    view = args.view
    if view == "main":
        device = main_camera_device()
        width, height, profile_fps = 640, 480, 15
    else:
        device = os.getenv("CAPTURE_PATH", WRIST_DEVICE)
        width, height, profile_fps = 960, 600, 10
    fps = int(os.getenv("CAPTURE_FPS", str(profile_fps)))
    if fps != profile_fps:
        raise ValueError(f"{view}: expected capture rate {profile_fps} Hz")
    quality = int(os.getenv("JPEG_QUALITY", "90"))
    intrinsics_metadata = {}
    if args.factory_intrinsics:
        if view != "main":
            parser.error("--factory-intrinsics requires --view main")
        from openarm_tools.openarm_teach.realsense_intrinsics import RGB_INTRINSICS_METADATA, read_factory_rgb_intrinsics

        device = str(Path(device).resolve())
        intrinsics = read_factory_rgb_intrinsics(device, (width, height), fps)
        intrinsics_metadata[RGB_INTRINSICS_METADATA] = json.dumps(intrinsics, allow_nan=False)

    cap = cv2.VideoCapture(device, cv2.CAP_V4L2)

    if not cap.isOpened():
        raise RuntimeError(f"Cannot open camera: {device}")

    try:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        cap.set(cv2.CAP_PROP_FPS, fps)
        cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        actual_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        actual_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)

        fourcc = int(cap.get(cv2.CAP_PROP_FOURCC))
        fmt = "".join(
            chr((fourcc >> (8 * i)) & 255)
            for i in range(4)
        )

        print(
            f"[{view}] {device}: {actual_width}x{actual_height} {actual_fps:.2f} FPS {fmt}",
            flush=True
        )

        if (actual_width, actual_height, actual_fps, fmt) != (width, height, fps, "YUYV"):
            raise RuntimeError(f"{view}: expected YUYV {width}x{height} at {fps} Hz")

        node = Node()
        frames = 0
        read_errors = 0
        start = time.monotonic()

        print(f"[{view}] Dora node ready", flush=True)

        for event in node:
            kind = event["type"]

            if kind == "STOP":
                break

            if kind == "INPUT_CLOSED":
                if event.get("id") == "tick":
                    break
                continue

            if kind == "ERROR":
                raise RuntimeError(str(event.get("error")))

            if kind != "INPUT" or event["id"] != "tick":
                continue

            for attempt in range(3):
                ok, frame = cap.read()

                if ok and frame is not None and frame.size > 0:
                    capture_time_ns = time.time_ns()
                    break

                read_errors += 1
                print(
                    f"[{view}] Read failed, "
                    f"attempt {attempt + 1}/3",
                    flush=True
                )
                time.sleep(0.1)
            else:
                raise RuntimeError(
                    f"{view}: camera failed after 3 read attempts"
                )

            if frame.shape != (height, width, 3):
                raise RuntimeError(f"{view}: expected a BGR frame at the negotiated resolution")
            ok, encoded = cv2.imencode(
                ".jpeg",
                frame,
                [cv2.IMWRITE_JPEG_QUALITY, quality]
            )

            if not ok:
                raise RuntimeError("JPEG encoding failed")

            metadata = dict(event["metadata"])
            metadata.pop("timestamp", None)

            metadata.update({
                "encoding": "jpeg",
                "capture_time_ns": capture_time_ns,
                "width": int(frame.shape[1]),
                "height": int(frame.shape[0]),
                "primitive": "image",
            })
            metadata.update(intrinsics_metadata)

            node.send_output(
                "image",
                pa.array(encoded.ravel()),
                metadata
            )

            frames += 1

            if frames % 200 == 0:
                elapsed = time.monotonic() - start
                print(
                    f"[{view}] frames={frames}, "
                    f"avg_fps={frames / elapsed:.2f}, "
                    f"read_errors={read_errors}",
                    flush=True
                )

    finally:
        cap.release()
        print(f"[{view}] Camera released", flush=True)


if __name__ == "__main__":
    main()
