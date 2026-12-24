import sys,json,csv,re
from pathlib import Path
import numpy as np
root=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(root/'scripts'))
from plot_sitl import load,interp,locally_aligned_reference
from score_sitl import clearance_samples
rows=list(csv.DictReader(Path('/home/sheng-hao/Documents/Codex/2026-12-24/new-chat-2/outputs/最终批次全部尝试.csv').open()))
cached={}
for line in Path('/home/sheng-hao/Documents/Codex/2026-12-24/new-chat-2/work/failure-analysis.log').read_text().splitlines():
 try:
  old=json.loads(line);cached[old['tag']]=old
 except (ValueError,KeyError):pass
results=[]
for row in rows:
 if row['tag'] in cached:
  results.append(cached[row['tag']]);continue
 p=Path(row['run_path']);d=load(p,None);s=(p/'traj.log').read_text(errors='replace');fc=(p/'fcu_client.log').read_text(errors='replace')
 r={k:row.get(k) for k in ['tag','world','speed_mps','repeat','status','reached','expected','abort_reason','replan_timeout_count','minco_rejections']}
 r['no_path_count']=s.count('Path search failed with [NO_PATH]')
 r['frontend_fail_count']=s.count('GenerateExpTrajectory failed with FAILED')
 r['position_deeply_occupied_count']=s.count('deeply occupied')
 def clr(x):
  x=np.atleast_2d(x);valid=np.isfinite(x).all(axis=1);answer=np.full(len(x),np.nan)
  if valid.any():
   a,b=clearance_samples(x[valid],d.world,d.radius);answer[valid]=np.minimum(a,b)
  return answer
 ts,ar=locally_aligned_reference(d)
 r['reference_min_m']=float(np.min(clr(d.wire[:,:3])))
 r['aligned_reference_min_m']=float(np.min(clr(ar)))
 contact=d.margin<=0
 r['first_contact_sim_s']=float(d.t[d.cw][np.flatnonzero(contact)[0]]) if contact.any() else None
 i=np.argmin(d.margin);time=float(d.t[d.cw][i]);x=interp(np.array([time]),d.t,d.p)[0]
 ref=interp(np.array([time]),d.wt,d.wire[:,:3])[0];aligned=interp(np.array([time]),ts,ar)[0]
 est=interp(np.array([time]),d.lt,d.lp)[0];fcu=interp(np.array([time]),d.ft,d.fp)[0]
 r.update(worst_time_s=time,truth_min_m=float(d.margin[i]),reference_at_worst_m=float(clr(ref)[0]),aligned_reference_at_worst_m=float(clr(aligned)[0]),truth_xyz=x.tolist(),reference_xyz=ref.tolist(),lio_error_at_worst_m=float(np.linalg.norm(x-est)),fcu_error_at_worst_m=float(np.linalg.norm(x-fcu)),tracking_error_at_worst_m=float(np.linalg.norm(x-ref)))
 t=d.t[d.tw][::12];xyz=d.p[d.tw][::12];li=interp(t,d.lt,d.lp);f=interp(t,d.ft,d.fp)
 valid=np.isfinite(li).all(axis=1)&np.isfinite(f).all(axis=1)
 r['lio_position_error_p90_m']=float(np.percentile(np.linalg.norm(li[valid]-xyz[valid],axis=1),90))
 r['fcu_position_error_p90_m']=float(np.percentile(np.linalg.norm(f[valid]-xyz[valid],axis=1),90))
 results.append(r);print(json.dumps(r,ensure_ascii=False),flush=True)
Path('/home/sheng-hao/Documents/Codex/2026-12-24/new-chat-2/outputs/最终批次失败分层分析.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
