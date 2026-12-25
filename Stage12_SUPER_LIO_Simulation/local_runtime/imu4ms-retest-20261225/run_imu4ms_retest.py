"""Three declared post-IMU-fix hexagon repeats; visible flights and bounded receive timing."""
import csv
import datetime
import fcntl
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

sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parents[1]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
sys.path.insert(0,str(WORK))
import stage12_campaign as campaign
ROOT=campaign.REPO


def digest(path):
    with Path(path).open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()


def main():
    signal.signal(signal.SIGTERM,campaign.stop_on_signal)
    guard=(WORK/'.4ms-retest.lock').open('a')
    fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
    resume=os.environ.get('STAGE12_RESUME_CAMPAIGN')
    name=resume or 'imu4ms-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    if not re.fullmatch(r'imu4ms-\d{8}-\d{6}',name):raise RuntimeError('invalid campaign name')
    out=WORK/'stage12_campaigns'/name
    if resume:
        rows=json.loads((out/'progress.json').read_text())['rows']
    else:
        out.mkdir(exist_ok=False)
        rows=[]
    state='准备3次预先声明的4m/s六边形复测'
    baseline=json.loads((ROOT/'.runs/missionA-final18-20261224-140738-f-forest_hex20_dense-4ms-r1-01-01/manifest.json').read_text())
    checks={
        'planner_binary':digest(baseline['planner']['fsm_node'])==baseline['planner']['fsm_node_sha256'],
        'planner_config':digest(baseline['planner']['config_src'])==baseline['planner']['config_sha256'],
        'lio_binary':digest(baseline['lio']['node'])==baseline['lio']['sha256'],
        'world':digest(baseline['world']['path'])==baseline['world']['sha256'],
        'calib':digest(baseline['calib']['path'])==baseline['calib']['sha256'],
        'fcu_params':all(digest(x['path'])==x['sha256'] for x in baseline['parms']),
        'sitl':all(digest(x['path'])==x['sha256'] for x in baseline['extra']),
    }
    for path in ['hku_super/super_planner/src/super_core/super_planner.cpp','sim/src/raycast.py','scripts/score_sitl.py']:
        checks[path]=subprocess.run(['git','-C',str(ROOT),'diff','--exit-code','--',path],capture_output=True).returncode==0
    if not all(checks.values()):raise RuntimeError('原配置或二进制变化：'+json.dumps(checks))
    config=dict(planned_attempts=3,world='forest_hex20_dense.yaml',speed_mps=4,
                comparison='post IMU isolation; same hex map/profile as pre-fix 0/3, observational comparison only',
                imu_worker=1,raycast_cpu_pulse_ms=0,receive_probe=True,
                baseline_checks=checks,static_world_once=1,batch_world_prisms=1,rviz_fps=30,
                planner_cores='2,10',power_profile='performance',scan_diagnostics=1,
                no_parameter_or_scoring_changes=True)
    (out/'campaign_config.json').write_text(json.dumps(config,ensure_ascii=False,indent=2)+'\n')
    def save():
        record=dict(campaign=name,state=state,planned=3,attempted=len(rows),passed=sum(r['status']=='pass' for r in rows),rows=rows,config=config)
        (out/'progress.json').write_text(json.dumps(record,ensure_ascii=False,indent=2)+'\n')
        columns=list(dict.fromkeys(k for r in rows for k in r)) or ['repeat','status']
        with (out/'results.csv').open('w') as f:
            writer=csv.DictWriter(f,fieldnames=columns);writer.writeheader();writer.writerows(rows)
        (HERE/'work/current_imu4ms_campaign.txt').write_text(str(out)+'\n')
    save();print(str(out),flush=True)
    try:
        for repeat in range(1,4):
            if any(r['repeat']==repeat for r in rows):continue
            if shutil.disk_usage(ROOT).free<2*1024**3:raise RuntimeError('可用空间低于2GiB')
            tag=f'{name}-hex4-r{repeat}'
            state=f'第{repeat}/3次可视化运行中';save()
            env=dict(os.environ,STAGE12_WORLD=config['world'],STAGE12_SPEED='4',STAGE12_TAG=tag,
                     STAGE12_AUTOCLOSE='1',STAGE12_STATIC_WORLD_ONCE='1',STAGE12_BATCH_WORLD_PRISMS='1',
                     STAGE12_RVIZ_FPS='30',STAGE12_SCAN_DIAGNOSTICS='1',
                     STAGE12_IMU_WORKER='1',STAGE12_RAYCAST_CPU_PULSE_MS='0')
            print(state+' '+tag,flush=True)
            receiver_path=out/f'{tag}-imu-receiver.json'
            existing_run=ROOT/'.runs'/f'missionA-{tag}-01-01'
            if (existing_run/'score.json').exists() and receiver_path.exists():
                # Recover a scored flight after a reporting-only error; never fly it twice.
                existing_events=[json.loads(line) for line in (WORK/'stage12_events'/f'{tag}.jsonl').read_text().splitlines()]
                rc=int(next(e['detail'] for e in existing_events if e['event']=='flight_finished'))
                evidence=json.loads((out/f'{tag}-visibility.json').read_text())
                visible=evidence['viewable'] is True
                print('Recovering existing scored flight, no repeat: '+tag,flush=True)
            else:
                receiver_path=out/f'{tag}-imu-receiver.json'
                probe_log=(out/f'{tag}-imu-probe.log').open('w')
                probe_command='source "$ROS_SETUP"\nexec taskset -c 17 python3 '+str(HERE/'work/probe_imu_topic.py')+' --output '+str(receiver_path)
                probe=subprocess.Popen([str(ROOT/'.build/native-run'),'bash','-c',probe_command],
                    env=dict(env,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID=os.environ.get('ROS_DOMAIN_ID','0')),
                    stdout=probe_log,stderr=subprocess.STDOUT,start_new_session=True)
                with (out/f'{tag}-launcher.log').open('w') as log:
                    child=subprocess.Popen(['bash',str(WORK/'run_stage12_current.sh'),'fly'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
                    visible=False
                    try:
                        while child.poll() is None:
                            if not visible:
                                tree=subprocess.run(['xwininfo','-root','-tree'],capture_output=True,text=True).stdout
                                for line in tree.splitlines():
                                    if 'stage12-current.rviz' in line and '("rviz2" "rviz2")' in line:
                                        wid=line.split()[0]
                                        info=subprocess.run(['xwininfo','-id',wid],capture_output=True,text=True).stdout
                                        if 'IsViewable' in info:
                                            visible=True
                                            (out/f'{tag}-visibility.json').write_text(json.dumps(dict(tag=tag,window_id=wid,viewable=True,window_info=info,time_utc=datetime.datetime.now(datetime.timezone.utc).isoformat()),ensure_ascii=False,indent=2)+'\n')
                            time.sleep(1)
                        rc=child.wait()
                    finally:
                        if child.poll() is None:
                            os.killpg(child.pid,signal.SIGTERM)
                            child.wait(timeout=30)
                        if probe.poll() is None:
                            # Signal the actual Python child so micromamba can return its exit code.
                            children=Path(f'/proc/{probe.pid}/task/{probe.pid}/children').read_text().split()
                            for pid in children:
                                if b'probe_imu_topic.py' in Path(f'/proc/{pid}/cmdline').read_bytes():
                                    os.kill(int(pid),signal.SIGTERM)
                        try:probe.wait(timeout=5)
                        except subprocess.TimeoutExpired:
                            os.killpg(probe.pid,signal.SIGTERM);probe.wait(timeout=5)
                        probe_log.close()
                if probe.returncode!=0 or not receiver_path.exists():
                    raise RuntimeError('independent receive probe failed; preserve available flight evidence')
            run=ROOT/'.runs'/f'missionA-{tag}-01-01'
            row=campaign.read_result(run,dict(kind='post_imu_isolation_retest',world=config['world'],speed_mps=4,repeat=repeat,tag=tag,exit_code=rc))
            log=(out/f'{tag}-launcher.log').read_text(errors='replace')
            health=next((line.strip() for line in log.splitlines() if 'health:' in line),'')
            match=re.search(r'flight_rtf=([0-9.]+).*cast_p50_ms=([0-9.]+) cast_max_ms=([0-9.]+) skipped=(\d+) coverage=(\d+)/(\d+)',health)
            row.update(rviz_window_viewable=visible,health=health,host_valid=False)
            if match:
                rtf,p50,maximum,skips,covered,expected=match.groups()
                row.update(flight_rtf=float(rtf),raycast_p50_ms=float(p50),raycast_max_ms=float(maximum),skipped_scans=int(skips),scan_coverage=f'{covered}/{expected}')
                row['host_valid']=.98<=float(rtf)<=1.02 and float(maximum)<=100 and int(skips)<=20 and int(covered)==int(expected)
            trajectory=(run/'traj.log').read_text(errors='replace') if (run/'traj.log').exists() else ''
            row.update(unverified_brake_count=trajectory.count('COMMITTED-BRAKE: no verified full stop'),
                       no_path_count=trajectory.count('Path search failed with [NO_PATH]'),
                       unknown_block_count=sum('BODY-CLEARANCE' in line and 'UNKNOWN' in line for line in trajectory.splitlines()))
            events=[json.loads(line) for line in (WORK/'stage12_events'/f'{tag}.jsonl').read_text().splitlines()]
            row['rviz_ready_recorded']=any(e['event']=='rviz_ready' for e in events)
            producer=json.loads((run/'scans.csv.imu-delivery.json').read_text())
            receiver=json.loads(receiver_path.read_text())
            manifest=json.loads((run/'manifest.json').read_text())
            row.update(imu_producer=producer,imu_receiver=receiver,receive_probe_path=str(receiver_path))
            row['imu_delivery_valid']=(producer['mode']=='independent' and producer['worker_error'] is None
                and producer['gaps_over_50ms']==0 and receiver['gaps_over_50ms']==0
                and producer['non_monotonic_source_stamps']==0 and receiver['non_monotonic_source_stamps']==0
                and receiver['received_count']>500)
            row['manifest_mode_valid']=(manifest['paths']['STAGE12_IMU_WORKER']=='1'
                and float(manifest['paths']['STAGE12_RAYCAST_CPU_PULSE_MS'])==0)
            row['combined_acceptance_pass']=(row['status']=='pass' and row['host_valid']
                and row['imu_delivery_valid'] and row['manifest_mode_valid'] and visible and row['landed'])
            rows.append(row);state=f'第{repeat}/3次已记录：{row["status"]}';save()
            print(json.dumps(row,ensure_ascii=False),flush=True)
            if rc not in (0,2) or row['status']=='unscored' or not row.get('landed') or not visible or not row['rviz_ready_recorded']:
                raise RuntimeError('退出、可视化或数据异常，保留本次后停止')
            if not row['host_valid'] or not row['imu_delivery_valid'] or not row['manifest_mode_valid']:
                raise RuntimeError('主机/IMU/模式核验未通过，保留本次后停止排查')
        state='3次预先声明的4m/s复测均完成，成功与失败全部保留';save();return 0
    except (Exception,KeyboardInterrupt) as e:
        state='停止：'+str(e);save();print(state,flush=True);return 1
    finally:print('结果目录：'+str(out),flush=True)


if __name__=='__main__':raise SystemExit(main())
