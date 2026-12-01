"""Stdlib-only persistent WebSocket control-frame latency probe, no inference."""
import argparse
import base64
import json
import os
import socket
import struct
import time


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,default=18821);p.add_argument('--count',type=int,default=15);a=p.parse_args()
    with socket.create_connection(('127.0.0.1',a.port),timeout=10) as s:
        s.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1)
        stream=s.makefile('rb')
        key=base64.b64encode(os.urandom(16)).decode()
        s.sendall((f'GET / HTTP/1.1\r\nHost: localhost:{a.port}\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n\r\n').encode())
        if b'101' not in stream.readline():raise ValueError('Websocket upgrade failed')
        while stream.readline()!=b'\r\n':pass
        def frame():
            b=stream.read(2)
            if len(b)!=2:raise EOFError()
            size=b[1]&127
            if size==126:size=struct.unpack('!H',stream.read(2))[0]
            elif size==127:size=struct.unpack('!Q',stream.read(8))[0]
            if b[1]&128:raise ValueError('Server frame must be unmasked')
            return b[0]&15,stream.read(size)
        frame() # Initial metadata.
        times=[]
        for i in range(a.count):
            payload=struct.pack('!I',i);mask=os.urandom(4)
            packet=bytes([0x89,0x80|len(payload)])+mask+bytes(v^mask[j%4] for j,v in enumerate(payload))
            began=time.perf_counter();s.sendall(packet)
            while True:
                opcode,response=frame()
                if opcode==10 and response==payload:break
                if opcode==8:raise EOFError('Closed')
            times.append((time.perf_counter()-began)*1000)
        print(json.dumps(dict(port=a.port,persistent_ping_ms=times,minimum_ms=min(times),mean_ms=sum(times)/len(times))))


if __name__=='__main__':main()
