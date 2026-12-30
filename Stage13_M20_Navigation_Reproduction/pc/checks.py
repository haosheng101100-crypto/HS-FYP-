"""Collect observations without changing the upstream LiDAR, planner, controller or pass criteria."""
import sys, json, math, tempfile, hashlib, platform, os
from pathlib import Path
from unittest.mock import patch
root=Path(__file__).resolve().parent
case,directory=sys.argv[1:]
out=Path(directory)
sys.path.insert(0,str(root/'m20/src/planner/plan_manage/test'))
import sim_m20_passage as p
import sim_m20_blocked as b
import sim_mode3_route as sim
result=dict(case=case,source=json.loads((root.parent/'source.json').read_text())['commit'],build='LiDAR-only PC, bridge dryrun',rmw=os.environ['RMW_IMPLEMENTATION'],ros=os.environ['ROS_DISTRO'],python=platform.python_version())
def save():
    (out/'report.json').write_text(json.dumps(result,indent=2,ensure_ascii=False,default=lambda n:n.item())+'\n')
def gitsha(f):
    data=Path(f).read_bytes()
    return hashlib.sha1(b'blob %d\0'%len(data)+data).hexdigest()
compute=sim._compute_summary
def measure(node,env,waypoints,history):
    summary=compute(node,env,waypoints,history)
    goal=waypoints[-1]
    result['summary']=summary
    result['final']=dict(position=[node.x,node.y,node.ground_z],xy_m=math.hypot(node.x-goal[0],node.y-goal[1]),z_m=abs(node.ground_z-goal[2]),speed_mps=math.hypot(node.vx,node.vy),yaw_rate_radps=node.vyaw)
    result['waypoints']=waypoints
    if history:
        result['max_recorded_x']=max(h['x'] for h in history)
        result['max_abs_final_5_vx']=max(abs(h['vx']) for h in history[-5:])
        result['max_abs_final_5_vy']=max(abs(h['vy']) for h in history[-5:])
        result['max_speed_final_5']=max(math.hypot(h['vx'],h['vy']) for h in history[-5:])
        if case in ('wall','low','outage'):
            result['margin_to_x_limit_m']=1.8-.49-result['max_recorded_x']
    save()
    return summary
simulate=sim.run_ros2_mode3_simulation
def observed(args,**kw):
    kw.setdefault('log_dir',out)
    callback=kw.get('observe_pose')
    result['params']={k:v for k,v in vars(args).items() if k not in ('pcd','route')}
    result['map']=Path(args.pcd).name
    result['map_sha']=gitsha(args.pcd)
    result['route_sha']=gitsha(args.route)
    if result['map']=='building_sc_2.pcd' and result['map_sha']!='7f9034ee5ece70aa4dacd924406fd14714c79ad9':
        raise ValueError("wrong PCD version")
    trace=[];last=None
    def observe(t,x,y,yaw):
        nonlocal last
        if callback:callback(t,x,y,yaw)
        last=[round(float(v),5) for v in (t,x,y,yaw)]
        if not trace or t-trace[-1][0]>=.098: trace.append(last)
    kw['observe_pose']=observe
    summary,history,env,wp,zones=simulate(args,**kw)
    if trace and last!=trace[-1]:trace.append(last)
    (out/'poses.json').write_text(json.dumps(trace,separators=(',',':')))
    log=(Path(kw['log_dir'])/'sim_mode3_planner.log').read_text(errors='replace')
    result['substitute_stop_logged']='settled at nearest reachable point' in log
    result['summary']=summary
    save()
    return summary,history,env,wp,zones
rc=1
try:
    with patch.object(sim,'_compute_summary',measure),patch.object(sim,'run_ros2_mode3_simulation',observed):
        if case in ('corner','block_exit','persistent'):
            kind='persistent' if case=='persistent' else 'corner'
            result['command']=f'sim_m20_passage.run({kind}, 1.0, 0.017, block_exit={case=="block_exit"})'
            with tempfile.TemporaryDirectory() as tmp:
                folder=Path(tmp)
                test=p.run(kind,1.,.017,folder,block_exit=case=='block_exit')
                for name in ('sim_mode3_controller.log','sim_mode3_planner.log'):
                    if (folder/name).exists():(out/name).write_bytes((folder/name).read_bytes())
            result['test']=test
            rc=0 if test.get('expected',test.get('ok',False)) else 1
            print('RESULT',json.dumps(test,ensure_ascii=False))
        else:
            result['command']='sim_m20_blocked.py '+case
            sys.argv=['sim_m20_blocked.py',case]
            try:
                b.main()
                rc=0
            except SystemExit as e:
                result['message']=str(e)
                print(e)
                rc=0 if e.code in (None,0) else 1
except Exception as exc:
    result['exception']=repr(exc)
    rc=2
    raise
finally:
    result['exit']=rc
    save()
sys.exit(rc)
