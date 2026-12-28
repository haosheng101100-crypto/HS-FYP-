"""Declared visible small-square campaign; retain every scored and invalid attempt."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parents[1]
WORK = Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT = WORK/'stage12-data/super_super_apm'
sys.path.insert(0,str(WORK))
import stage12_campaign as campaign


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def stop_child(child):
    if child and child.poll() is None:
        os.killpg(child.pid,signal.SIGTERM)
        try: child.wait(timeout=25)
        except subprocess.TimeoutExpired:
            os.killpg(child.pid,signal.SIGKILL);child.wait()


def visible_rviz():
    tree=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True).stdout
    for line in tree.splitlines():
        if 'stage12-current.rviz - RViz' in line and '("rviz2" "rviz2")' in line:
            info=subprocess.run(['xwininfo','-id',line.split()[0]],capture_output=True,text=True).stdout
            if 'IsViewable' in info:return True
    return False


def main():
    def interrupted(signum,frame):raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM,interrupted)
    name=os.environ.get('REPAIR_CAMPAIGN','repair-small-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S'))
    out=WORK/'stage12_campaigns'/name;out.mkdir(exist_ok=False)
    (HERE/'work/current_repair_campaign.txt').write_text(str(out)+'\n')
    frozen={str(p.relative_to(ROOT)):sha(p) for p in [
        ROOT/'sim/worlds/small_square18.yaml',ROOT/'scripts/score_sitl.py',
        ROOT/'.build/ws_super/install/super_planner/lib/super_planner/fsm_node',
        ROOT/'hku_super/config/super_planner_repair_2ms.yaml',
        ROOT/'hku_super/config/super_planner_repair_4ms.yaml',
        ROOT/'sim/src/lidar_imu.py',ROOT/'sim/src/sensor_transport.py',
        ROOT/'sim/config/sensor_udp_loopback.xml',ROOT/'bridge_nodes/thin/planner_source_super.py']}
    config=dict(name=name,planned=[dict(speed=s,repeat=r) for s in [2,4] for r in [1,2,3]],
        world='small_square18.yaml',physical_score_radius_m=.225,planner_radius_m=.45,
        publication='ASYNCHRONOUS',transport='udp_loopback',hashes=frozen,
        comparison='versioned repair; new fixed small scene, not original dense matrix')
    (out/'campaign_config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
    rows=[];state='declared';child=probe=None
    def save():
        (out/'progress.json').write_text(json.dumps(dict(config=config,state=state,rows=rows),ensure_ascii=False,indent=2)+'\n')
    save();print(out,flush=True)
    try:
        for spec in config['planned']:
            speed,repeat=spec['speed'],spec['repeat']
            for path,digest in frozen.items():
                if sha(ROOT/path)!=digest:raise RuntimeError('frozen input changed: '+path)
            if shutil.disk_usage(ROOT).free<2*1024**3:raise RuntimeError('disk below2GiB')
            tag=f'{name}-{speed}ms-r{repeat}'
            state='running '+tag;save();print(state,flush=True)
            env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='0',
                STAGE12_WORLD='small_square18.yaml',STAGE12_SPEED=str(speed),STAGE12_TAG=tag,
                STAGE12_PLANNER_CONFIG=f'super_planner_repair_{speed}ms.yaml',
                STAGE12_AUTOCLOSE='1',STAGE12_SENSOR_TRANSPORT='udp_loopback',
                STAGE12_SENSOR_PUBLICATION_MODE='ASYNCHRONOUS',STAGE12_IMU_BOUNDARY_DIAGNOSTICS='1')
            receiver=out/(tag+'-imu-receiver.json')
            with (out/(tag+'-probe.log')).open('w') as plog,(out/(tag+'-launcher.log')).open('w') as log:
                command='source "$ROS_SETUP"; exec taskset -c 18 python3 '+str(HERE/'work/probe_imu_topic.py')+' --output '+str(receiver)
                probe=subprocess.Popen([str(ROOT/'.build/native-run'),'bash','-c',command],cwd=ROOT,
                    env=env,stdout=plog,stderr=subprocess.STDOUT,start_new_session=True)
                child=subprocess.Popen(['bash',str(WORK/'run_stage12_current.sh'),'fly'],env=env,
                    stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                visible=False;deadline=time.monotonic()+500
                try:
                    while child.poll() is None:
                        visible=visible or visible_rviz()
                        if probe.poll() is not None:raise RuntimeError('independent receiver exited')
                        if time.monotonic()>deadline:raise RuntimeError('launcher exceeded500s')
                        time.sleep(1)
                    rc=child.wait()
                finally:
                    stop_child(child);stop_child(probe);child=probe=None
            run=ROOT/'.runs'/f'missionA-{tag}-01-01'
            row=campaign.read_result(run,dict(tag=tag,speed_mps=speed,repeat=repeat,exit_code=rc))
            console=(out/(tag+'-launcher.log')).read_text(errors='replace')
            row.update(rviz_window_viewable=visible,receiver_path=str(receiver))
            health=next((line.strip() for line in console.splitlines() if 'health:' in line),'')
            row['health']=health
            match=re.search(r'flight_rtf=([0-9.]+).*cast_p50_ms=([0-9.]+) cast_max_ms=([0-9.]+) skipped=(\d+) coverage=(\d+)/(\d+)',health)
            row['host_valid']=False
            if match:
                rtf,p50,maximum,skips,covered,expected=match.groups()
                row.update(flight_rtf=float(rtf),raycast_p50_ms=float(p50),raycast_max_ms=float(maximum),skipped_scans=int(skips),coverage=f'{covered}/{expected}')
                row['host_valid']=.98<=float(rtf)<=1.02 and float(maximum)<=100 and int(skips)<=20 and covered==expected
            events_path=WORK/'stage12_events'/(tag+'.jsonl')
            events=[json.loads(x) for x in events_path.read_text().splitlines()] if events_path.exists() else []
            row['rviz_ready_recorded']=any(e['event']=='rviz_ready' for e in events)
            if receiver.exists():row['imu_receiver']=json.loads(receiver.read_text())
            delivery=run/'scans.csv.imu-delivery.json'
            if delivery.exists():row['imu_sender']=json.loads(delivery.read_text())
            if (run/'score.json').exists():row['score_sha256']=sha(run/'score.json')
            rows.append(row);state='recorded '+tag;save();print(json.dumps(row,ensure_ascii=False),flush=True)
            if rc not in (0,2) or row['status']=='unscored' or not row.get('landed') or not visible or not row['rviz_ready_recorded']:
                raise RuntimeError('launch/landing/visibility/scoring invalid; retained attempt')
            if not row['host_valid']:raise RuntimeError('host gate failed; retained attempt')
        state='six attempts completed';save();return 0
    except (Exception,KeyboardInterrupt) as exc:
        state='stopped: '+str(exc);save();print(state,flush=True);return 1
    finally:
        stop_child(child);stop_child(probe);print('Evidence: '+str(out),flush=True)


if __name__=='__main__':raise SystemExit(main())
