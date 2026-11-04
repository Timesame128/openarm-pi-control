"""Bounded control-thread timing evidence and cyclic-GC exclusion."""
import collections,gc,time

class Timing:
    def __init__(self):
        self.previous_wall=None;self.previous_cpu=None;self.events=collections.deque(maxlen=32);self.gc_start={}
        self.gc_was_enabled=None
    def gc_event(self,phase,info):
        generation=info['generation']
        if phase=='start':self.gc_start[generation]=time.monotonic()
        else:
            began=self.gc_start.pop(generation,None)
            if began is not None:self.events.append(dict(generation=generation,wall_s=time.monotonic()-began))
    def begin_control(self,exclude_gc=True):
        gc.collect();self.gc_was_enabled=gc.isenabled()
        gc.callbacks.append(self.gc_event)
        if exclude_gc:gc.disable()
    def end_control(self):
        if self.gc_event in gc.callbacks:gc.callbacks.remove(self.gc_event)
        if self.gc_was_enabled:gc.enable()
    def begin(self):
        wall=time.monotonic();cpu=time.process_time()
        self.current=dict(start_wall=wall,start_cpu=cpu,interval_wall_s=None if self.previous_wall is None else wall-self.previous_wall,
            interval_cpu_s=None if self.previous_cpu is None else cpu-self.previous_cpu,stages_ms={})
        self.mark_wall=wall;self.previous_wall=wall;self.previous_cpu=cpu
    def mark(self,label):
        now=time.monotonic();self.current['stages_ms'][label]=(now-self.mark_wall)*1000;self.mark_wall=now
    def record(self):
        return dict(self.current,gc_enabled=gc.isenabled(),recent_gc=list(self.events))
