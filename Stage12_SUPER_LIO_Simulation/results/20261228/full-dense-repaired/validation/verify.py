"""Independent re-reading of final original evidence; no score rewriting."""
import hashlib,json,sys
from pathlib import Path
import yaml
BASE=Path(__file__).resolve().parent;ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
WORK=ROOT.parents[1]


def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def main():
 p=json.loads((BASE/'progress.json').read_text());cfg=json.loads((BASE/'campaign_config.json').read_text());assert p['state']=='all18 completed'
 rows=p['rows'];assert len(rows)==18 and p['config']==cfg
 assert [r['index'] for r in rows]==list(range(1,19))
 assert [r['speed'] for r in rows]==[2]*9+[4]*9
 for name,digest in cfg['hashes'].items():assert sha(ROOT/name)==digest,name
 records=[]
 for spec,row in zip(cfg['planned'],rows):
  for key,value in spec.items():assert row[key]==value,(key,row['index'])
  assert row['state']=='completed' and row['landed'] and row['rviz_window_viewable'] and row['rviz_ready_recorded'] and row['flight_finished_recorded']
  assert row['source_commit']==cfg['source_commit']
  run=Path(row['run_path']);score=json.loads((run/'score.json').read_text());manifest=json.loads((run/'manifest.json').read_text())
  assert score['status']==row['status'] and sha(run/'score.json')==row['score_sha256']
  assert score['native_truth']['body_radius_m']==.225
  assert score['waypoints']['reached']==row['reached'] and score['waypoints']['expected']==row['expected']
  assert score['native_truth']['contact_samples']==row['contact_samples']
  assert manifest['world']['sha256']==cfg['hashes']['sim/worlds/'+row['world']]
  planner=f'hku_super/config/super_planner_repair_{row["speed"]}ms.yaml'
  assert manifest['planner']['config_sha256']==cfg['hashes'][planner]==sha(run/'planner_used.yaml')
  assert yaml.safe_load((run/'planner_used.yaml').read_text())['super_planner']['robot_r']==.45
  assert any(f'guided_limits_pva_{row["speed"]}ms_' in Path(x['path']).name for x in manifest['parms'])
  for parm in manifest['parms']:assert sha(parm['path'])==parm['sha256']
  assert any(x['sha256']==cfg['hashes']['.build/ardupilot/build/sitl/bin/arducopter.tap-patched'] for x in manifest['extra'])
  for key,value in [('STAGE12_TRUTH_TRANSPORT','udp_loopback'),('STAGE12_TRUTH_PUBLICATION_MODE','ASYNCHRONOUS'),('STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS','1')]:assert manifest['paths'][key]==value
  sender=json.loads((run/'scans.csv.imu-delivery.json').read_text());receiver=json.loads((BASE/'runs'/row['tag']/'imu-receiver.json').read_text());truth=json.loads((run/'tap.csv.truth-boundaries.json').read_text())
  imu_ok=all(x['gaps_over_50ms']==0 and x['source_gaps_over_10ms']==0 and x['non_monotonic_source_stamps']==0 for x in [sender,receiver])
  truth_ok=truth['input']['max_gap_ms']<=50 and truth['fanout']['max_gap_ms']<=50 and truth['fanout']['failures']==0
  assert row['imu_continuity_ok']==imu_ok and row['truth_chain_ok']==truth_ok
  env=truth['metadata']['effective_environment'];assert env['RMW_FASTRTPS_PUBLICATION_MODE']=='ASYNCHRONOUS' and env['ROS_LOCALHOST_ONLY']=='0' and env['ROS_AUTOMATIC_DISCOVERY_RANGE']=='SYSTEM_DEFAULT'
  for maps in [truth['metadata']['proc_maps'],sender['transport']]:
   assert not maps['maps_truncated'] and maps['maps_error'] is None and not maps['fastrtps_shm_mappings']
  assert row['combined_ok']==(row['status']=='pass' and row['host_valid'] and imu_ok and truth_ok)
  analysis=json.loads((BASE/'runs'/row['tag']/'analysis.json').read_text());assert analysis['score_sha256']==row['score_sha256']
  assert analysis['raw_source_non_monotonic']==0
  records.append(dict(index=row['index'],tag=row['tag'],status=row['status'],score_sha256=row['score_sha256'],host_valid=row['host_valid'],imu_continuity_ok=imu_ok,truth_chain_ok=truth_ok,combined_ok=row['combined_ok']))
 result=dict(ok=True,source_commit=cfg['source_commit'],attempts_checked=18,frozen_files_checked=len(cfg['hashes']),all_score_hashes_verified=True,actual_visualization_and_landing_verified=True,all_used_maps_configs_fcu_params_and_binary_hashes_verified=True,receiver_count_difference_not_used_as_loss=True,records=records)
 (BASE/'verification.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');print('PASS:18 original scores, frozen inputs, profile pairing, actual visualization/landing and independent continuity flags')


if __name__=='__main__':main()
