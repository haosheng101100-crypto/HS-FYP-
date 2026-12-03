import json,time,statistics,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]))
import numpy as np
from stage6.filter import UKF
from stage6.model import MODES,Limits
from tests_core.test_sampling_optimization import reference
from stage6 import forecast
results=[]
for name,variance,speed in [('tight',1e-10,1.),('moderate',.03,1.),('broad',.2,1.),('rejected',1e-12,20.)]:
 timings={'old':[],'new':[]}
 for repeat in range(16):
  for label,module in ([('old',reference),('new',forecast)] if repeat%2==0 else [('new',forecast),('old',reference)]):
   start=time.perf_counter()
   for mode in MODES:
    mean=np.array([0.,0.,3.1,speed,.1,.2,0.,0.]);f=UKF(mean,np.eye(8)*variance,mode)
    module.sample_paths(f,np.arange(.05,2.01,.05),12,np.random.default_rng(23),Limits())
   timings[label].append((time.perf_counter()-start)*1000)
 med={k:statistics.median(v[2:]) for k,v in timings.items()}
 results.append(dict(case=name,median_ms=med,speedup=med['old']/med['new']))
print(json.dumps(results,indent=2))
Path(__file__).with_name('benchmark.json').write_text(json.dumps(results,indent=2))
