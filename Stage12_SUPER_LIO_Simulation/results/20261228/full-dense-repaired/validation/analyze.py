"""Offline full-matrix analysis; scoring and online estimates are never altered."""
import csv,hashlib,json,math,re,sys
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parents[2];BASE=Path(__file__).resolve().parent
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from plot_sitl import load,interp
from check_ground_kinematics import liftoff_consistency
OUT=HERE/'outputs/full-dense-20261228'


def clean(value):
 if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
 if isinstance(value,list):return [clean(v) for v in value]
 if isinstance(value,float) and not math.isfinite(value):return None
 return value


def analyze(row):
 run=Path(row['run_path']);score=json.loads((run/'score.json').read_text())
 assert hashlib.sha256((run/'score.json').read_bytes()).hexdigest()==row['score_sha256']
 assert score['status']==row['status'] and score['native_truth']['body_radius_m']==.225
 d=load(run,None);actual=interp(d.lt,d.t,d.p);height=d.lp[:,2]-actual[:,2];height=height[np.isfinite(height)]
 with (run/'tap.csv').open() as stream:ground=liftoff_consistency(list(csv.DictReader(stream)))
 log=re.sub(r'\x1b\[[0-9;]*[a-zA-Z]','',(run/'traj.log').read_text(errors='replace'))
 keys=['RestReplanTimeout','UNSAFE-STOP','UnsafeExpiredEndpoint','PlanFromRest failed','COMMITTED-BRAKE','GOAL-PVA: no clear stop','GenerateExpTrajectory failed','Failed in A star','TrajOpt failed','Minco exp_traj opt failed','change state from','Astar','No path','NO_PATH','occupied']
 events=[x for x in log.splitlines() if any(k in x for k in keys)]
 selected=events if len(events)<=80 else events[:40]+events[-40:]
 times=np.arange(d.start,min(d.stop,d.start+600),.2)
 trajectory=interp(times,d.t,d.p)
 lio_times=np.arange(d.start,min(d.end,d.start+600),.2)
 lio=interp(lio_times,d.lt,d.lp);truth=interp(lio_times,d.t,d.p)
 reason='任务通过'
 if row['status']!='pass':
  if row['contact_samples']>0:reason='原始真值检测到接触，原任务评分失败'
  elif 'RestReplanTimeout' in log:reason=f'8秒恢复期限内未生成可用轨迹，随后降落（搜索预算耗尽{log.count("seconds time limit exceeded.")}次，优化拒绝{log.count("TrajOpt failed")}次）'
  elif 'UNSAFE-STOP' in log or 'UnsafeExpiredEndpoint' in log:reason='没有验证安全的后续制动轨迹，紧急退出后降落'
  elif row.get('abort_reason'):reason=row['abort_reason']
  else:reason='原任务判据未通过，详见原评分和保留事件'
 receiver=json.loads((BASE/'runs'/row['tag']/'imu-receiver.json').read_text())
 phases=list(csv.DictReader((run/'phase.csv').open()));takeoff=next((float(x['t_sim_us'])/1e6 for x in phases if x['phase']=='takeoff'),None)
 delayed=[dict(event,preflight=(event['after_source_us']/1e6<takeoff) if takeoff is not None else None) for event in receiver['largest_gaps'] if event['gap_ms']>50]
 result=dict(receiver_delays=delayed,receiver_only_long_gap_observed=bool(delayed) and row['imu_sender_max_ms']<=50 and row['truth_fanout_max_ms']<=50,tag=row['tag'],score_sha256=row['score_sha256'],reason=reason,ground=ground,
  height_error=dict(abs_max_m=float(np.max(np.abs(height))),abs_p95_m=float(np.percentile(np.abs(height),95))) if len(height) else None,
  raw_source_max_gap_us=int(round(np.max(np.diff(d.t))*1e6)),raw_source_non_monotonic=int(np.sum(np.diff(d.t)<=0)),
  peak_horizontal_mps=float(np.max(np.linalg.norm(d.v[d.tw,:2],axis=1))) if d.tw.any() else None,
  recovery_counts={k:log.count(k) for k in ['RestReplanTimeout','UNSAFE-STOP','UnsafeExpiredEndpoint','PlanFromRest failed','COMMITTED-BRAKE: no verified full stop','seconds time limit exceeded.','TrajOpt failed','GOAL-PVA: no clear stop','GenerateExpTrajectory failed']},
  events=dict(matched=len(events),retained=len(selected),lines=selected),
  coordinate_alignment='existing frozen preflight R_WL/t_WL; offline only',
  plot=dict(time_s=(times-d.start).tolist(),truth_xyz_m=trajectory.tolist(),height_time_s=(lio_times-d.start).tolist(),height_error_m=(lio[:,2]-truth[:,2]).tolist()))
 return clean(result)


def main():
 OUT.mkdir(parents=True,exist_ok=True)
 progress=json.loads((BASE/'progress.json').read_text());assert progress['state']=='all18 completed'
 rows=progress['rows'];assert len(rows)==18
 for row in rows:
  target=BASE/'runs'/row['tag']/'analysis.json'
  if not target.exists():target.write_text(json.dumps(analyze(row),ensure_ascii=False,indent=2,allow_nan=False)+'\n')
  a=json.loads(target.read_text())
  log=re.sub(r'\x1b\[[0-9;]*[a-zA-Z]','',(Path(row['run_path'])/'traj.log').read_text(errors='replace'))
  pva=log.count('GOAL-PVA: no clear stop')
  a['recovery_counts']['GOAL-PVA: no clear stop']=pva
  a['recovery_counts']['GenerateExpTrajectory failed']=log.count('GenerateExpTrajectory failed')
  if row['status']!='pass' and 'RestReplanTimeout' in log:
   a['reason']=f'8秒恢复期限内未生成可用轨迹，随后降落（搜索预算耗尽{log.count("seconds time limit exceeded.")}次，优化拒绝{log.count("TrajOpt failed")}次，过点刹停延续拒绝{pva}次）'
  keys=['RestReplanTimeout','UNSAFE-STOP','UnsafeExpiredEndpoint','PlanFromRest failed','COMMITTED-BRAKE','GOAL-PVA: no clear stop','GenerateExpTrajectory failed','Failed in A star','TrajOpt failed','Minco exp_traj opt failed','change state from','Astar','No path','NO_PATH','occupied']
  events=[x for x in log.splitlines() if any(k in x for k in keys)];selected=events if len(events)<=80 else events[:40]+events[-40:]
  a['events']=dict(matched=len(events),retained=len(selected),lines=selected)
  a['goal_pva_evidence']=[x for x in log.splitlines() if 'PVA goal at' in x or 'GOAL 2/3' in x][:8]
  target.write_text(json.dumps(a,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
  console=(BASE/'runs'/row['tag']/'launcher.log').read_text();ref=re.search(r'super_ref=(\d+)',row['health']);row.update(reference_messages=int(ref.group(1)) if ref else None,launcher_gradeable='==> GRADEABLE' in console,
   analysis_path=str(target),height_error=a['height_error'],ground=a['ground'],failure_reason=a['reason'],peak_horizontal_mps=a['peak_horizontal_mps'],recovery_counts=a['recovery_counts'],receiver_delays=a['receiver_delays'],receiver_only_long_gap_observed=a['receiver_only_long_gap_observed'])
  print(row['index'],row['status'],a['reason'],flush=True)
 data=dict(date='2026-12-28',config=progress['config'],rows=rows,scope='18 fixed current-repair sorties on three original complete maps; speed-first order; all attempts retained',
  totals=dict(attempted=len(rows),task_pass=sum(r['status']=='pass' for r in rows),combined_pass=sum(r['combined_ok'] for r in rows),host_valid=sum(r['host_valid'] for r in rows),imu_valid=sum(r['imu_continuity_ok'] for r in rows),truth_valid=sum(r['truth_chain_ok'] for r in rows),contact_runs=sum(r['contact_samples']>0 for r in rows)),
  limitations=['Current repair planning envelope0.45m differs from original0.25m; original score body0.225m unchanged. This is not an unchanged upstream algorithm reproduction.',
   'Prior2D fixed-altitude geometry check showed dense hex disconnected at0.45m. This does not prove all possible3D trajectories impossible.',
   'Finite runs and bounded boundary probes do not establish exact native waits of historical325/340ms or permanent absence of gaps.',
   'Speed names are profile limits; actual speed varies around obstacles and corners. Historical results remain separately archived.'])
 (OUT/'原完整工况修复版18轮核验20261228.json').write_text(json.dumps(data,ensure_ascii=False,indent=2,allow_nan=False)+'\n')
 return data


if __name__=='__main__':main()
