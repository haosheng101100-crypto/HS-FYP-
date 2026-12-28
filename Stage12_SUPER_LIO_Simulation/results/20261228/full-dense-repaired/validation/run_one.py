"""One frozen, visibly rendered original-map sortie, with all outcomes retained."""
import argparse,hashlib,json,os,re,shutil,signal,subprocess,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parents[2]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work');ROOT=WORK/'stage12-data/super_super_apm'
sys.path.insert(0,str(HERE/'work'));sys.path.insert(0,str(WORK))
from run_small_square_repair import stop_child,visible_rviz
import stage12_campaign as campaign
BASE=Path(__file__).resolve().parent


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def save(path,data):
    temp=path.with_suffix('.tmp');temp.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n');temp.replace(path)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('index',type=int);args=parser.parse_args()
    config=json.loads((BASE/'campaign_config.json').read_text());spec=next(s for s in config['planned'] if s['index']==args.index)
    directory=BASE/'runs'/spec['tag'];directory.mkdir(parents=True,exist_ok=False)
    row=dict(spec,state='starting',source_commit=config['source_commit'],frozen_hashes=config['hashes'],run_path=str(ROOT/'.runs'/f'missionA-{spec["tag"]}-01-01'))
    def interrupted(signum,frame):raise KeyboardInterrupt(f'signal {signum}')
    signal.signal(signal.SIGTERM,interrupted);signal.signal(signal.SIGINT,interrupted)
    output=directory/'result.json';save(output,row);child=probe=None
    try:
        if shutil.disk_usage(ROOT).free<2*1024**3:raise RuntimeError('disk below2GiB')
        if subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()!=config['source_commit']:raise RuntimeError('source commit changed')
        for name,digest in config['hashes'].items():
            if sha(ROOT/name)!=digest:raise RuntimeError('frozen input changed: '+name)
        env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID='0',STAGE12_WORLD=spec['world'],STAGE12_SPEED=str(spec['speed']),
            STAGE12_TAG=spec['tag'],STAGE12_AUTOCLOSE='1',STAGE12_PLANNER_CONFIG=f'super_planner_repair_{spec["speed"]}ms.yaml',
            STAGE12_IMU_BOUNDARY_DIAGNOSTICS='1',STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS='1',
            STAGE12_SENSOR_TRANSPORT='udp_loopback',STAGE12_SENSOR_PUBLICATION_MODE='ASYNCHRONOUS',
            STAGE12_TRUTH_TRANSPORT='udp_loopback',STAGE12_TRUTH_PUBLICATION_MODE='ASYNCHRONOUS')
        with (directory/'launcher.log').open('w') as log,(directory/'probe.log').open('w') as plog:
            command='source "$ROS_SETUP"; exec taskset -c 18 python3 '+str(HERE/'work/probe_imu_topic.py')+' --output '+str(directory/'imu-receiver.json')
            probe=subprocess.Popen([str(ROOT/'.build/native-run'),'bash','-c',command],cwd=ROOT,env=env,stdout=plog,stderr=subprocess.STDOUT,start_new_session=True)
            child=subprocess.Popen(['bash',str(WORK/'run_stage12_current.sh'),'fly'],env=env,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            visible=False;deadline=time.monotonic()+900
            while child.poll() is None:
                visible=visible or visible_rviz()
                if probe.poll() is not None:raise RuntimeError('independent receiver exited')
                if time.monotonic()>deadline:raise RuntimeError('launcher exceeded900s')
                time.sleep(1)
            rc=child.wait();stop_child(probe);probe=None
        run=Path(row['run_path']);row.update(campaign.read_result(run,dict(tag=spec['tag'],speed_mps=spec['speed'],exit_code=rc)))
        score=json.loads((run/'score.json').read_text());assert score['native_truth']['body_radius_m']==config['score_body_radius_m']
        row.update(state='completed',score_sha256=sha(run/'score.json'),rviz_window_viewable=visible)
        events=WORK/'stage12_events'/(spec['tag']+'.jsonl')
        lifecycle=[json.loads(x) for x in events.read_text().splitlines()] if events.exists() else []
        row['rviz_ready_recorded']=any(e['event']=='rviz_ready' for e in lifecycle)
        row['flight_finished_recorded']=any(e['event']=='flight_finished' for e in lifecycle)
        row['health']=next((x.strip() for x in (directory/'launcher.log').read_text().splitlines() if 'health:' in x),'')
        match=re.search(r'flight_rtf=([0-9.]+).*cast_p50_ms=([0-9.]+) cast_max_ms=([0-9.]+) skipped=(\d+) coverage=(\d+)/(\d+)',row['health'])
        row['host_valid']=False
        if match:
            rtf,p50,maximum,skips,covered,expected=match.groups()
            row.update(flight_rtf=float(rtf),raycast_p50_ms=float(p50),raycast_max_ms=float(maximum),skipped_scans=int(skips),coverage=f'{covered}/{expected}')
            row['host_valid']=.98<=float(rtf)<=1.02 and float(maximum)<=100 and int(skips)<=20 and covered==expected
        sender=json.loads((run/'scans.csv.imu-delivery.json').read_text());receiver=json.loads((directory/'imu-receiver.json').read_text())
        truth=json.loads((run/'tap.csv.truth-boundaries.json').read_text())
        row.update(imu_sender_max_ms=sender['max_publish_gap_ms'],imu_receiver_max_ms=receiver['max_publish_gap_ms'],
            imu_continuity_ok=all(x['gaps_over_50ms']==0 and x['source_gaps_over_10ms']==0 and x['non_monotonic_source_stamps']==0 for x in [sender,receiver]),
            truth_input_max_ms=truth['input']['max_gap_ms'],truth_fanout_max_ms=truth['fanout']['max_gap_ms'],
            truth_publish_max_ms=truth['stages']['truth.odom_publish']['max_wall_ms'],truth_fanout_failures=truth['fanout']['failures'],
            truth_chain_ok=truth['input']['max_gap_ms']<=50 and truth['fanout']['max_gap_ms']<=50 and truth['fanout']['failures']==0,
            truth_shm_maps=truth['metadata']['proc_maps'],truth_transport=truth['metadata']['effective_environment'],sensor_transport=sender['transport'])
        row['combined_ok']=row['status']=='pass' and row['host_valid'] and row['imu_continuity_ok'] and row['truth_chain_ok']
        save(output,row)
        if rc not in [0,2] or row['status']=='unscored' or not row['landed'] or not visible or not row['rviz_ready_recorded'] or not row['flight_finished_recorded']:
            raise RuntimeError('launch/score/landing/visualization invalid; retained')
        if not row['host_valid']:raise RuntimeError('host gate failed; retained, pause for diagnosis')
        print(json.dumps({k:row.get(k) for k in ['index','world','speed','repeat','status','reached','expected','contact_samples','min_clearance_m','combined_ok','health']},ensure_ascii=False),flush=True)
        return 0
    except (Exception,KeyboardInterrupt) as exc:
        row['state']='stopped';row['error']=str(exc);save(output,row);print(row['error'],flush=True);return 1
    finally:stop_child(child);stop_child(probe)


if __name__=='__main__':raise SystemExit(main())
