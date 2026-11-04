"""Fixed-layout local mmap frame with sequence/timestamp consistency checks."""
import mmap
from pathlib import Path
import struct

import numpy as np

PIXELS=224*224*3
TOTAL=16+2*PIXELS+32+64


class SharedFrame:
    def __init__(self,path,create=False):
        self.path=Path(path)
        if create:
            with self.path.open('xb') as f:f.truncate(TOTAL)
        if self.path.stat().st_size!=TOTAL:raise ValueError('Wrong shared frame size')
        self.file=self.path.open('r+b' if create else 'rb')
        self.map=mmap.mmap(self.file.fileno(),TOTAL,access=mmap.ACCESS_WRITE if create else mmap.ACCESS_READ)

    def write(self,sequence,observation_ns,main,wrist,state,raw):
        for x in (main,wrist):
            if x.shape!=(224,224,3) or x.dtype!=np.uint8:raise ValueError('Need native uint8 RGB')
        state=np.asarray(state,np.float32);raw=np.asarray(raw,np.float64)
        if state.shape!=(8,) or raw.shape!=(8,) or not np.isfinite(state).all() or not np.isfinite(raw).all():
            raise ValueError('Need finite calibrated states')
        self.map[16:16+PIXELS]=main.tobytes();self.map[16+PIXELS:16+2*PIXELS]=wrist.tobytes()
        self.map[16+2*PIXELS:16+2*PIXELS+32]=state.tobytes();self.map[-64:]=raw.tobytes()
        self.map[:16]=struct.pack('<QQ',int(sequence),int(observation_ns))

    def payload(self,sequence,observation_ns,prompt):
        if struct.unpack('<QQ',self.map[:16])!=(sequence,observation_ns):raise ValueError('Shared frame identity mismatch')
        # Views are safe only while the producer holds its in-flight flag. The
        # packed transport message owns its bytes before the acknowledgement.
        value={'observation/image':np.frombuffer(self.map,dtype=np.uint8,count=PIXELS,offset=16).reshape(224,224,3),
               'observation/wrist_image':np.frombuffer(self.map,dtype=np.uint8,count=PIXELS,offset=16+PIXELS).reshape(224,224,3),
               'observation/state':np.frombuffer(self.map,dtype=np.float32,count=8,offset=16+2*PIXELS),
               'prompt':prompt}
        return value

    def close(self):
        self.map.close();self.file.close()
