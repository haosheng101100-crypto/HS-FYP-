"""Record the final sample while letting the upstream CLI decide the outcome."""
import json,sys,math
from pathlib import Path
root=Path(__file__).resolve().parent
sys.path.insert(0,str(root/'m20/src/planner/plan_manage/scripts'))
import sim_mode3_route as sim
dest=Path(sys.argv.pop(1)).resolve()
# Upstream observation callback, decimated to 10 Hz. No feedback into control.
last=None
track=(dest/'track.jsonl').open('w',buffering=1)
def position(t,x,y,yaw,final_speed=None):
    global last
    if last is not None and t-last[0]<.099 and final_speed is None:return
    speed=0.0 if last is None else math.hypot(x-last[1],y-last[2])/max(t-last[0],1e-6)
    if final_speed is not None:speed=final_speed
    last=(t,x,y)
    print(json.dumps([round(float(v),6) for v in (t,x,y,yaw,speed)],separators=(',',':')),file=track)
def on_pose(t,x,y,yaw):
    global latest
    latest=t
    position(t,x,y,yaw)
latest=0.0
original=sim._compute_summary
def observe(node,env,waypoints,history):
    result=original(node,env,waypoints,history)
    position(latest,node.x,node.y,node.yaw,math.hypot(node.vx,node.vy))
    track.close()
    x,y,z=map(float,waypoints[-1])
    audit=dict(original_goal=[x,y,z],final_ground_position=[node.x,node.y,node.ground_z],
       xy_error_m=math.hypot(node.x-x,node.y-y),z_error_m=abs(node.ground_z-z),
       speed_m_s=math.hypot(node.vx,node.vy),yaw_rate_rad_s=node.vyaw,
       route_status=node.route_status,reason=node.done_reason)
    (dest/'endpoint.json').write_text(json.dumps(audit,indent=2))
    return result
sim._compute_summary=observe
run=sim.run_ros2_mode3_simulation
sim.run_ros2_mode3_simulation=lambda args:run(args,log_dir=str(dest),observe_pose=on_pose)
sim.main()
