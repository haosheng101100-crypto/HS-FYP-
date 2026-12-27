"""Bounded independent IMU delivery; no fabricated, reordered or interpolated samples."""
import heapq
import math
import queue
import threading
import time
from types import SimpleNamespace
import numpy as np


class ImuDeliveryStats:
    def __init__(self):
        self.count=0
        self.previous=None
        self.histogram=[0]*2001
        self.maximum_ms=0.0
        self.max_source_gap_us=0
        self.source_over_10=self.source_over_50=0
        self.over_10=self.over_20=self.over_50=self.non_monotonic=0
        self.largest=[]

    def observe(self,stamp):
        now=time.monotonic()
        self.count+=1
        if self.previous is not None:
            wall,old_stamp=self.previous
            source_gap=int(stamp)-old_stamp
            self.max_source_gap_us=max(self.max_source_gap_us,source_gap)
            self.source_over_10+=source_gap>10000
            self.source_over_50+=source_gap>50000
            gap=(now-wall)*1000
            self.maximum_ms=max(self.maximum_ms,gap)
            self.histogram[min(int(gap/.5),2000)]+=1
            self.over_10+=gap>10
            self.over_20+=gap>20
            self.over_50+=gap>50
            self.non_monotonic+=stamp<=old_stamp
            item=(gap,int(old_stamp),int(stamp))
            if len(self.largest)<8:heapq.heappush(self.largest,item)
            elif item>self.largest[0]:heapq.heapreplace(self.largest,item)
        self.previous=(now,int(stamp))

    def summary(self):
        target=math.ceil(sum(self.histogram)*.99)
        cumulative=0
        p99=None
        for index,count in enumerate(self.histogram):
            cumulative+=count
            if target and cumulative>=target:p99=(index+1)*.5;break
        return dict(published=self.count,max_publish_gap_ms=self.maximum_ms,
            max_source_gap_us=self.max_source_gap_us,source_gaps_over_10ms=self.source_over_10,
            source_gaps_over_50ms=self.source_over_50,
            p99_gap_bucket_upper_ms=p99,gaps_over_10ms=self.over_10,gaps_over_20ms=self.over_20,
            gaps_over_50ms=self.over_50,non_monotonic_source_stamps=self.non_monotonic,
            largest_gaps=[dict(gap_ms=g,before_source_us=a,after_source_us=b)
                          for g,a,b in sorted(self.largest,reverse=True)])


class IndependentImu:
    def __init__(self,sensor,decode,publish,want_hz,decimation,max_queue=4096):
        self.sensor,self.decode,self.publish=sensor,decode,publish
        self.want_hz,self.decimation=want_hz,decimation
        self.queue=queue.Queue(maxsize=max_queue)
        self.received=self.published=0
        self.imu_every=self.imu_rate_hz=None
        self.rate_probe=[]
        self.previous=None
        self.error=None
        self.accepting=True
        self.state_lock=threading.Lock()
        self.thread=threading.Thread(target=self._run,name='sim-imu-publisher',daemon=True)
        self.thread.start()

    def submit(self,data):
        # Admission and closing share a lock: accepted data must precede the sentinel.
        with self.state_lock:
            if not self.accepting:return False
            try:self.queue.put_nowait(data);return True
            except queue.Full:
                self.error=RuntimeError('independent IMU queue full; stopping instead of silently losing samples')
                self.accepting=False
                return False

    def _process(self,sample):
        if sample is None:return
        stamp,_,_,_,gyro,accel=sample
        stamp=int(stamp)
        self.received+=1
        if self.imu_every is None:
            self.rate_probe.append(stamp)
            if len(self.rate_probe)>=40 and self.rate_probe[-1]>self.rate_probe[0]:
                rate=(len(self.rate_probe)-1)*1e6/(self.rate_probe[-1]-self.rate_probe[0])
                self.imu_every=self.decimation(rate,self.want_hz)
                self.imu_rate_hz=rate/self.imu_every
        if self.previous is None:
            history=SimpleNamespace(t=np.array([stamp],dtype=np.int64),
                gyro=np.asarray(gyro,dtype=float)[None,:],accel=np.asarray(accel,dtype=float)[None,:])
        else:
            old_stamp,old_gyro,old_accel=self.previous
            history=SimpleNamespace(t=np.array([old_stamp,stamp],dtype=np.int64),
                gyro=np.stack([old_gyro,gyro]),accel=np.stack([old_accel,accel]))
        if self.imu_every is not None and self.received%self.imu_every==0:
            # Same transform, lever arm, bias and noise. NumPy serializes shared Generator draws;
            # the concurrent channel interleaving can differ from the legacy scheduling.
            t,w,a=self.sensor.imu_sample(history,len(history.t)-1)
            self.publish(t,w,a)
            self.published+=1
        self.previous=(stamp,np.asarray(gyro,dtype=float).copy(),np.asarray(accel,dtype=float).copy())

    def _run(self):
        try:
            while True:
                item=self.queue.get()
                if item is None:break
                self._process(self.decode(item))
                if self.error is not None:break
        except Exception as exc:
            with self.state_lock:
                if self.error is None:self.error=exc
                self.accepting=False

    def check(self):
        if self.error is not None:raise RuntimeError('independent IMU delivery failed') from self.error

    def close(self):
        with self.state_lock:
            self.accepting=False
        # Do not hold the state lock while waiting for the worker or queue space.
        if self.thread.is_alive():
            try:self.queue.put(None,timeout=1)
            except queue.Full:pass
            self.thread.join(timeout=3)
        with self.state_lock:
            if self.thread.is_alive() and self.error is None:
                self.error=RuntimeError('independent IMU publisher did not stop')
