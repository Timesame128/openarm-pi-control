"""Forced SSH command: expiring byte stream to one loopback model endpoint.

No shell command execution, filesystem writes, forwarding control or credential
access. Install only after approval with authorized_keys restrict + command=.
"""
import argparse
import math
import os
import select
import signal
import socket
import time


def validate_lease(expires,now):
    remaining=expires-now
    if not math.isfinite(remaining) or not 0<remaining<=8*3600+60:
        raise ValueError('Model transport lease expired or exceeds eight hours')
    return remaining


def relay(source_fd,destination_fd,connection,deadline):
    while time.time()<deadline:
        ready,_,_=select.select([source_fd,connection],[],[],min(.5,max(0.,deadline-time.time())))
        for item in ready:
            if item==source_fd:
                data=os.read(source_fd,65536)
                if not data:return
                connection.sendall(data)
            else:
                data=connection.recv(65536)
                if not data:return
                view=memoryview(data)
                while view:
                    written=os.write(destination_fd,view)
                    if written<=0:raise BrokenPipeError('SSH output closed')
                    view=view[written:]


def main():
    p=argparse.ArgumentParser();p.add_argument('--port',type=int,choices=(8000,8001),default=8001)
    p.add_argument('--expires',required=True,type=float);a=p.parse_args()
    remaining=validate_lease(a.expires,time.time())
    signal.alarm(max(1,math.ceil(remaining)))
    with socket.create_connection(('127.0.0.1',a.port),timeout=5) as connection:
        connection.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1);connection.settimeout(5)
        relay(0,1,connection,a.expires)


if __name__=='__main__':main()
