"""Summarize the three declared repeats; diagnose existing records offline only."""
import csv
import json
import shutil
import sys
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parents[1]
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from plot_sitl import load,interp,locally_aligned_reference,columns
from score_sitl import clearance_samples

out=Path((HERE/'work/current_imu4ms_campaign.txt').read_text().strip())
progress=json.loads((out/'progress.json').read_text())
assert len(progress['rows'])==3
analyses=[]
for row in progress['rows']:
    run=ROOT/'.runs'/f"missionA-{row['tag']}-01-01"
    data=load(run,None)
    def clearance(points):
        points=np.atleast_2d(points)
        valid=np.isfinite(points).all(axis=1)
        result=np.full(len(points),np.nan)
        if valid.any():
            a,b=clearance_samples(points[valid],data.world,data.radius)
            result[valid]=np.minimum(a,b)
        return result
    times,aligned=locally_aligned_reference(data)
    index=int(np.argmin(data.margin));time=float(data.t[data.cw][index])
    truth=interp(np.array([time]),data.t,data.p)[0]
    reference=interp(np.array([time]),data.wt,data.wire[:,:3])[0]
    local=interp(np.array([time]),times,aligned)[0]
    lio=interp(np.array([time]),data.lt,data.lp)[0]
    phases=list(csv.DictReader((run/'phase.csv').open()))
    start=float(next(p['t_sim_us'] for p in phases if p['phase']=='takeoff'))
    end=float(next(p['t_sim_us'] for p in phases if p['phase']=='land'))
    nav=columns(run/'nav.csv',['t_us','age_s'])
    nav=nav[(nav[:,0]>=start)&(nav[:,0]<=end)]
    wire=columns(run/'wire.csv',['cmd_source_us','p_l_x','p_l_y','p_l_z','v_l_x','v_l_y','v_l_z','a_l_x','a_l_y','a_l_z','cmd_rx_mono_us','wire_tx_mono_us'])
    source=columns(run/'traj.csv.cmd.csv',['t_us','x_l','y_l','z_l','vx_l','vy_l','vz_l','ax_l','ay_l','az_l'])
    _,unique=np.unique(source[:,0],return_index=True);source=source[unique]
    indices=np.searchsorted(source[:,0],wire[:,0]);selected=np.flatnonzero(indices<len(source))
    selected=selected[np.abs(source[indices[selected],0]-wire[selected,0])<1]
    result=dict(repeat=row['repeat'],tag=row['tag'],status=row['status'],
                aligned_reference_min_m=float(np.nanmin(clearance(aligned))),
                worst_time_sim_s=time,truth_min_m=float(data.margin[index]),
                reference_at_worst_m=float(clearance(reference)[0]),
                aligned_reference_at_worst_m=float(clearance(local)[0]),
                truth_to_reference_at_worst_m=float(np.linalg.norm(truth-reference)),
                lio_error_at_worst_m=float(np.linalg.norm(truth-lio)),
                nav_age_flight_p99_ms=float(np.percentile(nav[:,1],99)*1000),
                bridge_delay_p99_ms=float(np.percentile((wire[:,11]-wire[:,10])/1000,99)),
                matched_command_samples=len(selected),
                matched_pva_max_abs=float(np.max(np.abs(source[indices[selected],1:10]-wire[selected,1:10]))))
    analyses.append(result)
target=HERE/"outputs/IMU修复后4米每秒几何诊断20261225.json"
target.write_text(json.dumps(analyses,ensure_ascii=False,indent=2)+"\n")
print(json.dumps(analyses,ensure_ascii=False,indent=2))
