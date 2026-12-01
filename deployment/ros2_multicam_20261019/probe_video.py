"""Read V4L2 node capabilities/formats, without starting video streams."""
import errno
import fcntl
import glob
import json
import os
import struct
import sys
from pathlib import Path


def query(fd, request, size, values=()):
    buf = bytearray(size)
    if values:
        struct.pack_into("=" + "I" * len(values), buf, 0, *values)
    fcntl.ioctl(fd, request, buf, True)
    return buf


def enumerate_node(path):
    with open(path, "rb", buffering=0) as stream:
        fd = stream.fileno()
        cap = query(fd, 0x80685600, 104)
        name = bytes(cap[16:48]).split(b"\0")[0].decode(errors="replace")
        caps = struct.unpack_from("=I", cap, 88)[0]
        formats = []
        if caps & 1:
            for index in range(32):
                try:
                    fmt = query(fd, 0xC0405602, 64, (index, 1))
                except OSError as exc:
                    if exc.errno == errno.EINVAL:
                        break
                    raise
                pixel = struct.unpack_from("=I", fmt, 44)[0]
                fourcc = bytes(fmt[44:48]).decode(errors="replace")
                sizes = []
                for number in range(40):
                    try:
                        size = query(fd, 0xC02C564A, 44, (number, pixel))
                    except OSError as exc:
                        if exc.errno == errno.EINVAL:
                            break
                        raise
                    kind, width, height = struct.unpack_from("=III", size, 8)
                    rates = []
                    if kind == 1:
                        for rate_index in range(32):
                            try:
                                rate = query(fd, 0xC034564B, 52, (rate_index, pixel, width, height))
                            except OSError as exc:
                                if exc.errno == errno.EINVAL:
                                    break
                                raise
                            rate_type, numerator, denominator = struct.unpack_from("=III", rate, 16)
                            if rate_type != 1:
                                break
                            rates.append(round(denominator / numerator, 3))
                    sizes.append({"width": width, "height": height, "type": kind, "fps": rates})
                formats.append({"fourcc": fourcc, "sizes": sizes})
        return {"node": path, "name": name, "device_caps": caps, "formats": formats,
                "by_path": [p for p in glob.glob("/dev/v4l/by-path/*") if os.path.realpath(p) == path]}


def main():
    result = []
    for path in sorted(glob.glob("/dev/video*")):
        try:
            result.append(enumerate_node(path))
        except OSError as exc:
            result.append({"node": path, "error": str(exc)})
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
