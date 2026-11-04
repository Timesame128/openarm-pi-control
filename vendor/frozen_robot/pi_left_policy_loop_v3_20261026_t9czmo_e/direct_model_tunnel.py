"""Ubuntu-only loopback listener to an approved forced-command SSH model stream."""
import argparse
import json
import os
from pathlib import Path
import select
import signal
import socket
import subprocess
import time


def main():
    p=argparse.ArgumentParser();p.add_argument('--directory',required=True,type=Path)
    p.add_argument('--port',type=int,default=18841);p.add_argument('--duration',type=int,default=8*3600)
    a=p.parse_args();root=a.directory.resolve()
    key=root/'model_ed25519';known=root/'known_hosts'
    if key.stat().st_mode&0o077:raise ValueError('Model-only private key must be owner-only')
    if not 1<=a.duration<=8*3600 or not known.is_file():raise ValueError('Bad tunnel configuration')
    stopping=[False]
    def stop(*_):stopping[0]=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    expires=time.monotonic()+a.duration;sequence=0
    args=['ssh','-T','-o','BatchMode=yes','-o','IdentitiesOnly=yes','-o','StrictHostKeyChecking=yes',
          '-o','HostKeyAlias=[connect.westb.seetacloud.com]:52760','-o','UserKnownHostsFile='+str(known),
          '-o','ServerAliveInterval=15','-o','ServerAliveCountMax=2','-o','ConnectTimeout=8',
          '-i',str(key),'-p','52760','root@116.172.66.188']
    with socket.socket() as listener:
        listener.setsockopt(socket.SOL_SOCKET,socket.SO_REUSEADDR,1)
        listener.bind(('127.0.0.1',a.port));listener.listen(2);listener.settimeout(.5)
        print(json.dumps(dict(event='listening',port=a.port,interface='127.0.0.1',pid=os.getpid())),flush=True)
        while not stopping[0] and time.monotonic()<expires:
            try:client,_=listener.accept()
            except socket.timeout:continue
            sequence+=1;process=None
            with client,(root/f'ssh_connection_{sequence}_{time.time_ns()}.stderr.log').open('xb') as error:
                client.setsockopt(socket.IPPROTO_TCP,socket.TCP_NODELAY,1);client.settimeout(5)
                try:
                    process=subprocess.Popen(args,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=error,bufsize=0)
                    while not stopping[0] and time.monotonic()<expires:
                        ready,_,_=select.select([client,process.stdout],[],[],.5)
                        for item in ready:
                            data=client.recv(65536) if item is client else os.read(process.stdout.fileno(),65536)
                            if not data:raise EOFError()
                            if item is client:
                                view=memoryview(data)
                                while view:
                                    sent=os.write(process.stdin.fileno(),view)
                                    if sent<=0:raise BrokenPipeError('SSH input closed')
                                    view=view[sent:]
                            else:client.sendall(data)
                        if process.poll() is not None:break
                except (EOFError,OSError):pass
                finally:
                    if process is not None:
                        if process.poll() is None:process.terminate()
                        try:process.wait(timeout=3)
                        except subprocess.TimeoutExpired:process.kill();process.wait()


if __name__=='__main__':main()
