"""Offline fixed-frame evidence; never feeds truth to any online node."""
import csv
import json
from pathlib import Path
import sys
import numpy as np

ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from check_ground_kinematics import liftoff_consistency
from plot_sitl import load,interp


def analyze(run):
    with (run/'tap.csv').open() as stream:ground=liftoff_consistency(list(csv.DictReader(stream)))
    d=load(run,None);truth_at_lio=interp(d.lt,d.t,d.p)
    error=d.lp[:,2]-truth_at_lio[:,2]
    assert len(error)>0 and np.all(np.isfinite(error))
    takeoff=ground['first_release']['time_s'];mask=(d.lt>=takeoff)&(d.lt<=takeoff+5)
    stats=lambda e:dict(signed_min_m=float(np.min(e)),signed_max_m=float(np.max(e)),
                        abs_p95_m=float(np.percentile(np.abs(e),95)),abs_max_m=float(np.max(np.abs(e))))
    result=dict(run_path=str(run),ground=ground,original_score=d.report,
        coordinate_alignment='existing frozen preflight R_WL/t_WL; offline only, unchanged online estimates',
        lio_height_error=stats(error),takeoff_first_five_seconds=stats(error[mask]) if mask.any() else None,
        final_lio_error_m=float(error[-1]),truth_peak_horizontal_mps=float(np.max(np.linalg.norm(d.v[d.tw,:2],axis=1))),
        raw_source_max_gap_us=int(round(float(np.max(np.diff(d.t)))*1e6)),
        raw_source_non_monotonic=int(np.sum(np.diff(d.t)<=0)))
    # 10 Hz evidence, capped to this short sortie; original native CSV remains local.
    times=np.arange(d.start,min(d.end,d.start+180),.1)
    points=interp(times,d.t,d.p);lio=interp(times,d.lt,d.lp)
    result['plot_samples']=dict(time_s=(times-d.start).tolist(),truth_xyz_m=points.tolist(),lio_xyz_m=lio.tolist())
    return result


if __name__=='__main__':
    run=Path(sys.argv[1]);out=Path(sys.argv[2]);out.write_text(json.dumps(analyze(run),ensure_ascii=False,indent=2)+'\n')
    data=json.loads(out.read_text());print(json.dumps({k:v for k,v in data.items() if k not in ['plot_samples','original_score']},ensure_ascii=False))
