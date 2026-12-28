"""One visible, version-recorded diagnostic sortie; every result is retained."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

HERE=Path(__file__).resolve().parents[2]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT=WORK/'stage12-data/super_super_apm'
sys.path.insert(0,str(HERE/'work'));sys.path.insert(0,str(WORK))
from run_small_square_repair import stop_child,visible_rviz
import stage12_campaign as campaign


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--speed',type=int,choices=[2,4],required=True)
    parser.add_argument('--tag',required=True);parser.add_argument('--role',default='diagnostic')
    args=parser.parse_args()
    if not args.tag.replace('-','').replace('_','').isalnum():raise ValueError('invalid tag')
    out=HERE/'work/two_issue/runs'/args.tag;out.mkdir(parents=True,exist_ok=False)
    def interrupted(signum,frame):raise KeyboardInterrupt(f'signal{signum}')
    signal.signal(signal.SIGTERM,interrupted)
    env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='0',STAGE12_WORLD='small_square18.yaml',
        STAGE12_SPEED=str(args.speed),STAGE12_TAG=args.tag,STAGE12_AUTOCLOSE='1',
        STAGE12_PLANNER_CONFIG=f'super_planner_repair_{args.speed}ms.yaml',
        STAGE12_IMU_BOUNDARY_DIAGNOSTICS='1',STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS='1',
        STAGE12_SENSOR_TRANSPORT='udp_loopback',STAGE12_SENSOR_PUBLICATION_MODE='ASYNCHRONOUS',
        STAGE12_TRUTH_TRANSPORT='udp_loopback',STAGE12_TRUTH_PUBLICATION_MODE='ASYNCHRONOUS')
    record=dict(tag=args.tag,speed_mps=args.speed,role=args.role,state='starting',out=str(out),
        source_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        source_hashes={p:hashlib.sha256((ROOT/p).read_bytes()).hexdigest() for p in [
            'sim/legacy/truth_rx.py','sim/src/truth_diagnostics.py','sim/src/lidar_imu.py',
            'sim/src/truth_transport.py','sim/src/sensor_transport.py',
            '.build/ardupilot/build/sitl/bin/arducopter.tap-patched']})
    def save():(out/'result.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
    save();probe=child=None
    try:
        with (out/'launcher.log').open('w') as log,(out/'probe.log').open('w') as plog:
            cmd='source "$ROS_SETUP"; exec taskset -c 18 python3 '+str(HERE/'work/probe_imu_topic.py')+' --output '+str(out/'imu-receiver.json')
            probe=subprocess.Popen([str(ROOT/'.build/native-run'),'bash','-c',cmd],cwd=ROOT,
                env=env,stdout=plog,stderr=subprocess.STDOUT,start_new_session=True)
            child=subprocess.Popen(['bash',str(WORK/'run_stage12_current.sh'),'fly'],env=env,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            visible=False;deadline=time.monotonic()+500
            while child.poll() is None:
                visible=visible or visible_rviz()
                if probe.poll() is not None:raise RuntimeError('independent receiver exited')
                if time.monotonic()>deadline:raise RuntimeError('launcher exceeded500s')
                time.sleep(1)
            rc=child.wait();stop_child(probe);probe=None
        run=ROOT/'.runs'/f'missionA-{args.tag}-01-01'
        record.update(campaign.read_result(run,dict(tag=args.tag,speed_mps=args.speed,exit_code=rc)))
        record.update(state='completed',rviz_window_viewable=visible,console=str(out/'launcher.log'))
        for key,path in [('imu_receiver',out/'imu-receiver.json'),('imu_sender',run/'scans.csv.imu-delivery.json'),
                         ('truth_boundaries',run/'tap.csv.truth-boundaries.json')]:
            if path.exists():record[key]=json.loads(path.read_text())
        events=WORK/'stage12_events'/(args.tag+'.jsonl')
        record['rviz_ready_recorded']=events.exists() and any(json.loads(x)['event']=='rviz_ready' for x in events.read_text().splitlines())
        record['health']=next((x.strip() for x in (out/'launcher.log').read_text().splitlines() if 'health:' in x),'')
        save();print(json.dumps({k:record.get(k) for k in ['tag','status','reached','expected','contact_samples','min_clearance_m','health','rviz_window_viewable']},ensure_ascii=False),flush=True)
        if rc not in [0,2] or record['status']=='unscored' or not record.get('landed') or not visible or not record['rviz_ready_recorded']:
            raise RuntimeError('invalid launch/landing/score/visibility; retained attempt')
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        record['state']='stopped';record['error']=str(exc);save();print(record['error'],flush=True);return 1
    finally:stop_child(child);stop_child(probe)


if __name__=='__main__':raise SystemExit(main())
