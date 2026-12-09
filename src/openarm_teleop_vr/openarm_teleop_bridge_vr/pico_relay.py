"""One-way PICO UDP 5100 relay from the Windows Wi-Fi adapter into VMware NAT."""
import argparse
from ipaddress import IPv4Address
import socket
import time

PORT = 5100
HEADSET = "172.20.66.57"
VM = "192.168.142.128"


def route_to(peer):
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as route:
        route.connect((peer, PORT))
        return route.getsockname()[0]


def forward(incoming, outgoing, headset, ubuntu, stop):
    last = 0
    while not stop():
        try:
            data, peer = incoming.recvfrom(65535)
        except socket.timeout:
            if last and time.monotonic() - last > 1:
                print("未收到新的手柄包。请检查头显网络及应用状态。", flush=True)
                last = 0
            continue
        if peer[0] != headset or not 0 < len(data) <= 512:
            continue
        try:
            outgoing.sendto(data, ubuntu)
        except ConnectionResetError:
            # Windows can report an earlier ICMP error before Ubuntu opens preview.
            continue
        tag = data.lstrip().partition(b" ")[0].upper()
        if tag in (b"LEFT", b"RIGHT", b"LEFT_ABS", b"RIGHT_ABS", b"L", b"R"):
            if not last:
                print(f"收到 {headset} 的手柄数据，正在转发到 Ubuntu。", flush=True)
            last = time.monotonic()


def main():
    parser = argparse.ArgumentParser(description="PICO APK → Windows Wi-Fi → Ubuntu VMware")
    parser.add_argument("--headset", default=HEADSET, help="PICO 的 Wi-Fi IPv4 地址（默认 %(default)s）")
    parser.add_argument("--ubuntu", default=VM, help="Ubuntu 虚拟机 IPv4 地址")
    args = parser.parse_args()
    headset, ubuntu = str(IPv4Address(args.headset)), str(IPv4Address(args.ubuntu))
    lan, vmnet = route_to(headset), route_to(ubuntu)
    if lan == vmnet or headset in (lan, vmnet, ubuntu) or not IPv4Address(headset).is_private:
        parser.error("请填写与电脑在同一局域网的头显 IPv4 地址。")
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as incoming, \
            socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as outgoing:
        incoming.bind((lan, PORT))
        incoming.settimeout(.25)
        outgoing.bind((vmnet, 0))
        print(f"在 PICO 的 OpenArmX 应用里填写 ROS 主机 IP  {lan}", flush=True)
        print(f"只接收 {headset} → {lan}:{PORT} → {ubuntu}:{PORT}，Ubuntu 来源为 {vmnet}。")
        print("Ubuntu 选择「官方 PICO APK · 无线」和「双手预览」。保持本窗口打开，Ctrl+C 结束。", flush=True)
        try:
            forward(incoming, outgoing, headset, (ubuntu, PORT), lambda: False)
        except KeyboardInterrupt:
            pass


if __name__ == "__main__":
    main()
