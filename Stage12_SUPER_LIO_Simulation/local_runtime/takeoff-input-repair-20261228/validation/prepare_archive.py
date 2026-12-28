"""Archive compact evidence and the delta from the previous published source."""
from pathlib import Path
import csv,hashlib,json,subprocess
HERE=Path(__file__).resolve().parents[2]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT=WORK/'stage12-data/super_super_apm';OUT=HERE/'outputs/takeoff-input-20261228'
BASE='Stage12_SUPER_LIO_Simulation';RESULT=BASE+'/results/20261228';DETAIL=RESULT+'/takeoff-input'
RUNTIME=BASE+'/local_runtime/takeoff-input-repair-20261228'
SOURCE=['docs/takeoff_input_repair_20261228.md','scripts/check_ground_kinematics.py','scripts/check_sitl_ground_contact.py','scripts/write_manifest.py',
 'setup/patch_ardupilot_tap.sh','sim/legacy/truth_rx.py','sim/patches/ardupilot-ground-contact.patch',
 'sim/src/sensor_transport.py','sim/src/truth_diagnostics.py','sim/src/truth_transport.py',
 'tests/test_ground_kinematics.py','tests/test_truth_diagnostics.py','tests/test_truth_transport.py']


def main():
 data=json.loads((OUT/'起飞高度与输入空档修复核验20261228.json').read_text());entries=[]
 def add(path,content):entries.append(dict(path=path,mode='100644',type='blob',content=content))
 def file(path,source):add(path,Path(source).read_text())
 for name in ['起飞高度与输入空档修复复测结论20261228.md','起飞高度与输入空档修复核验20261228.json','takeoff_height_comparison.svg']:
  file(RESULT+'/'+name,OUT/name)
 for name in ['historical_failed_4ms_analysis.json','truth_publish_capture.json']:
  file(DETAIL+'/'+name,OUT/name)
 for row in data['rows']:
  run=Path(row['run_path']);target=DETAIL+'/runs/'+row['tag'];directory=HERE/'work/two_issue/runs'/row['tag']
  for name in ['score.json','manifest.json','phase.csv','planner_used.yaml','scans.csv.imu-delivery.json','scans.csv.imu-boundaries.json','tap.csv.truth-boundaries.json']:
   file(target+'/'+name,run/name)
  for name in ['imu-receiver.json','launcher.log']:
   file(target+'/'+name,directory/name)
  summary=json.loads((directory/'result.json').read_text())
  for key in ['truth_boundaries','imu_sender','imu_receiver']:summary.pop(key,None)
  summary['archive_note']='Nested diagnostics are stored once in their named sidecar files; original full result remains local.'
  add(target+'/result.summary.json',json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
  analysis=json.loads((directory/'analysis.json').read_text());analysis.pop('original_score',None)
  if row not in data['rows'][4:]:analysis.pop('plot_samples',None)
  analysis['score_sha256']=row['score_sha256']
  add(target+'/analysis.summary.json',json.dumps(analysis,ensure_ascii=False,indent=2)+'\n')
  file(target+'/lifecycle.jsonl',WORK/'stage12_events'/(row['tag']+'.jsonl'))
 for name in ['ground_baseline_red.json','ground_predicate_red.log','ground_predicate_green.log',
              'truth_review_red.log','truth_review_green.log','truth_transport_red.log','truth_transport_green.log',
              'unit_final.log','full_check.log','build_dependencies.log','review.md','review_followup.md','final_review.md','plan.md']:
  file(DETAIL+'/checks/'+name,HERE/'work/two_issue'/name)
 build=(HERE/'work/two_issue/ground_build.log').read_text().splitlines()
 add(DETAIL+'/checks/ground_build.summary.log','Full compiler log remains local; configuration and successful ending retained.\n'+'\n'.join(build[:60]+build[-20:])+'\n')
 # A small native excerpt exposes the ground transition without reuploading full trajectories.
 for label,run in [('historical-4ms-fail',ROOT/'.runs/missionA-repair-small-20261228-144336-4ms-r1-01-01'),
                   ('final-4ms-r1',Path(data['rows'][5]['run_path']))]:
  with (run/'tap.csv').open() as f:raw=list(csv.DictReader(f))
  ground=-float(raw[0]['pd']);release=next(i for i,r in enumerate(raw) if -float(r['pd'])>ground+.002)
  t=float(raw[release]['t_us']);selected=[];last=-1e9
  first_move=next(i for i,r in enumerate(raw) if -float(r['pd'])>ground+.00001)
  for i,r in enumerate(raw):
   stamp=float(r['t_us'])
   if t-800000<=stamp<=t+300000 and (stamp-last>=20000 or i in [first_move-1,first_move,release]):
    selected.append(r);last=stamp
  import io
  output=io.StringIO();writer=csv.DictWriter(output,fieldnames=list(raw[0]));writer.writeheader();writer.writerows(selected)
  add(DETAIL+'/native-excerpts/'+label+'.csv',output.getvalue())
 for path in SOURCE:file(RUNTIME+'/'+path,ROOT/path)
 patch=subprocess.check_output(['git','diff','e3ff71b3693b5a5264eaba53d6b644cd9d73bc63',data['source_commit'],'--'],cwd=ROOT,text=True)
 add(RUNTIME+'/changes-from-e3ff71b.patch',patch)
 for name in ['run_case.py','run_fixed_all.py','analyze_case.py','report.py','plot.py','prepare_archive.py','build_ground.sh']:
  file(RUNTIME+'/validation/'+name,HERE/'work/two_issue'/name)
 file(RUNTIME+'/validation/probe_imu_topic.py',HERE/'work/probe_imu_topic.py')
 for name in ['run_stage12_current.sh','run_stage12_visual.sh']:
  file(RUNTIME+'/'+name,WORK/name)
 add(RUNTIME+'/README.md',f'''# 接地物理和真值转发部署修复快照

2026-12-28。本机源码提交`{data['source_commit']}`。本目录只含新改动，不是完整环境。

复现起点是[上一份reliability修复版](../reliability-repair-20261228/README.md)，其本机源码e3ff71b。先按该快照得到上一版，再应用一次`changes-from-e3ff71b.patch`；不要把本增量当作相对原上游的累计补丁。新增源码另存作可浏览文件，已包含在增量补丁中，不要重复叠加。

详见[实现和边界](docs/takeoff_input_repair_20261228.md)与[完整结果](../../results/20261228/起飞高度与输入空档修复复测结论20261228.md)。本轮仅复用旧机器环境重建锁定SITL（compile中间产物在/tmp，不复制工程）；实际使用的AP可执行哈希逐轮记录。必要旧版回滚只留本机，不上传二进制。

真值进程默认UDP127.0.0.1+ASYNCHRONOUS；`STAGE12_TRUTH_TRANSPORT=builtin`完整保留继承环境。传感器开关独立。诊断默认关闭；本轮固定打开真值/传感器边界诊断，每轮源码hash与模式见JSON。最终航次后仅改async说明文案和manifest三个truth字段，旧manifest不回填，原评分不改。实际窗口由可视入口打开并记录退出/电源恢复生命周期。

复现步骤（本机已有原生环境，不是新机器安装器）：

1. 恢复上一份e3ff71b源码后应用本增量；确认AP checkout仍为锁定提交且无手工改动。
2. 在项目目录用`.build/native-run bash setup/patch_ardupilot_tap.sh --build`重建三个补丁的SITL；空间有限时可参考本目录validation/build_ground.sh的临时输出方式（其路径为本机记录）。
3. `.build/native-run python3 scripts/check_sitl_ground_contact.py`和`.build/native-run bash -c 'source "$ROS_SETUP"; source .build/lio_ws/install/setup.bash; source .build/ws_super/install/setup.bash; make check'`核验。
4. 使用本机已有`run_stage12_current.sh fly`入口，环境设置`STAGE12_WORLD=small_square18.yaml STAGE12_SPEED=2 STAGE12_PLANNER_CONFIG=super_planner_repair_2ms.yaml STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS=1 STAGE12_IMU_BOUNDARY_DIAGNOSTICS=1`；4米档同时将SPEED和CONFIG改为4。入口打开真实RViz并保留生命周期，无需用户自行敲命令。

最终顺序2米1轮→4米3轮，每轮小方阵18柱、repair规划半径0.45米、原真实评分机体0.225米；原地图/噪声/传感器/飞控参数不硬改。有限通过不替代原密集工况矩阵。成功、失败、330ms中间异常及历史325ms不确定性完整保留。
''')
 inventory=dict(files_before_inventory=len(entries),bytes=sum(len(e['content'].encode()) for e in entries),files=[dict(path=e['path'],bytes=len(e['content'].encode()),sha256=hashlib.sha256(e['content'].encode()).hexdigest()) for e in entries])
 add(DETAIL+'/archive_inventory.json',json.dumps(inventory,ensure_ascii=False,indent=2)+'\n')
 payload=HERE/'work/two_issue/github_entries.json';payload.write_text(json.dumps(entries,ensure_ascii=False))
 print(json.dumps(dict(files=len(entries),bytes=sum(len(e['content'].encode()) for e in entries),payload=str(payload))))


if __name__=='__main__':main()
