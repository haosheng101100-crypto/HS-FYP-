"""Opt-in bounded stage timings; no I/O on the sensor's live sample paths."""
import atexit
import copy
import functools
import gc
import json
import os
from pathlib import Path
import threading
import time


class Probe:
    def __init__(self,path,threshold_ms=50,max_events=8):
        self.path=Path(path);self.threshold_ms=threshold_ms;self.max_events=max_events
        self.stages={};self.active={};self.last_input=None
        self.inputs=dict(count=0,max_gap_ms=0.0,largest=[])
        self.garbage=[];self.gc_start=None;self.closed=False
        self.lock=threading.RLock()
        self.metadata=dict(pid=os.getpid(),monotonic_ns=time.monotonic_ns(),time_ns=time.time_ns(),
                           affinity=sorted(os.sched_getaffinity(0)),threshold_ms=threshold_ms,
                           max_events_per_stage=max_events,
                           sensor_publication_mode=os.environ.get('STAGE12_SENSOR_PUBLICATION_MODE'),
                           rmw_publication_mode=os.environ.get('RMW_FASTRTPS_PUBLICATION_MODE'),
                           rmw_qos_from_xml=os.environ.get('RMW_FASTRTPS_USE_QOS_FROM_XML'))
        gc.callbacks.append(self._gc);atexit.register(self.close)

    def _keep(self,items,event,key='wall_ms'):
        items.append(event);items.sort(key=lambda x:x[key],reverse=True)
        del items[self.max_events:]

    def wrap(self,name,function,source=None):
        @functools.wraps(function)
        def measured(*args,**kwargs):
            if source=='input' and args:self.input(args[0])
            tid=threading.get_native_id()
            wall=time.monotonic_ns();cpu=time.thread_time_ns()
            stamp=int(args[0]) if source=='first' and args else None
            with self.lock:
                recording=not self.closed
                previous=self.active.get(tid)
                if recording:self.active[tid]=dict(stage=name,start_ns=wall,source_us=stamp)
            try:
                return function(*args,**kwargs)
            finally:
                end=time.monotonic_ns();elapsed=(end-wall)/1e6
                elapsed_cpu=(time.thread_time_ns()-cpu)/1e6
                with self.lock:
                    if recording and not self.closed:
                        state=self.stages.setdefault(name,dict(calls=0,max_wall_ms=0.0,over_threshold=0,largest=[]))
                        state['calls']+=1;state['max_wall_ms']=max(state['max_wall_ms'],elapsed)
                        if elapsed>self.threshold_ms:state['over_threshold']+=1
                        if len(state['largest'])<self.max_events or elapsed>state['largest'][-1]['wall_ms']:
                            self._keep(state['largest'],dict(start_ns=wall,end_ns=end,wall_ms=elapsed,
                                thread_cpu_ms=elapsed_cpu,tid=tid,source_us=stamp,last_input=self.last_input,
                                other_active={str(k):dict(v) for k,v in self.active.items() if k!=tid}))
                        if previous is None:self.active.pop(tid,None)
                        else:self.active[tid]=previous
        return measured

    def input(self,data):
        now=time.monotonic_ns()
        try:
            stamp=int(data[1]) if isinstance(data,tuple) else int(float(data.split(None,3)[2]))
        except (ValueError,IndexError):return
        with self.lock:
            if self.closed:return
            old=self.last_input;self.inputs['count']+=1
            if old is not None:
                gap=(now-old['monotonic_ns'])/1e6
                self.inputs['max_gap_ms']=max(self.inputs['max_gap_ms'],gap)
                if len(self.inputs['largest'])<self.max_events or gap>self.inputs['largest'][-1]['gap_ms']:
                    self._keep(self.inputs['largest'],dict(gap_ms=gap,before_source_us=old['source_us'],
                        after_source_us=stamp,start_ns=old['monotonic_ns'],end_ns=now),key='gap_ms')
            self.last_input=dict(monotonic_ns=now,source_us=stamp)

    def _gc(self,phase,info):
        with self.lock:
            if self.closed:return
            if phase=='start':
                self.gc_start=(time.monotonic_ns(),time.thread_time_ns(),threading.get_native_id())
            elif self.gc_start is not None:
                wall,cpu,tid=self.gc_start;self.gc_start=None
                event=dict(start_ns=wall,end_ns=time.monotonic_ns(),tid=tid,generation=info.get('generation'),
                    thread_cpu_ms=(time.thread_time_ns()-cpu)/1e6,collected=info.get('collected'))
                event['wall_ms']=(event['end_ns']-wall)/1e6
                if len(self.garbage)<self.max_events or event['wall_ms']>self.garbage[-1]['wall_ms']:
                    self._keep(self.garbage,event)

    def summary(self):
        with self.lock:
            return copy.deepcopy(dict(metadata=self.metadata,stages=self.stages,input=self.inputs,gc=self.garbage))

    def close(self):
        with self.lock:
            if self.closed:return
            self.closed=True
            snapshot=self.summary()
        if self._gc in gc.callbacks:gc.callbacks.remove(self._gc)
        atexit.unregister(self.close)
        try:
            self.path.write_text(json.dumps(snapshot,indent=2)+'\n')
        except OSError as exc:
            print('WARNING: cannot write optional IMU boundary diagnostics: '+str(exc),flush=True)
