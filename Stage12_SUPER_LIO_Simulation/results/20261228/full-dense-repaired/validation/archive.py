"""Compact evidence archive; prior runtime snapshots and old results stay intact."""
from pathlib import Path
import hashlib,json
BASE=Path(__file__).resolve().parent;HERE=BASE.parents[1];OUT=HERE/'outputs/full-dense-20261228'
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work');ROOT=WORK/'stage12-data/super_super_apm'
RESULT='Stage12_SUPER_LIO_Simulation/results/20261228';DETAIL=RESULT+'/full-dense-repaired'


def main():
 d=json.loads((OUT/'原完整工况修复版18轮核验20261228.json').read_text());entries=[]
 def add(path,content):entries.append(dict(path=path,mode='100644',type='blob',content=content))
 def file(path,source):add(path,Path(source).read_text())
 def boundary_summary(path,source):
  raw=Path(source).read_bytes();data=json.loads(raw);original=json.loads(raw)
  def compact(node):
   if isinstance(node,dict):
    for key,value in node.items():
     if key in ('largest','gc') and isinstance(value,list):
      selected=[];normal_kept=False
      for event in value:
       exceptional=event.get('wall_ms',event.get('gap_ms',0))>50
       if exceptional or not normal_kept:selected.append(event)
       if not exceptional:normal_kept=True
      node[key]=selected
     else:compact(value)
   elif isinstance(node,list):
    for value in node:compact(value)
  compact(data)
  def scalars(node,prefix=''):
   if isinstance(node,dict):
    result={}
    for key,value in node.items():result.update(scalars(value,prefix+'/'+key))
    return result
   if isinstance(node,list):return {}
   return {prefix:node}
  assert scalars(data)==scalars(original) and data['metadata']==original['metadata']
  data['archive_compaction']=dict(original_sha256=hashlib.sha256(raw).hexdigest(),
   scope='All scalar counters/maxima/metadata retained. Keep the worst normal event and all retained >50ms events per stage/stream; full original remains local.')
  add(path,json.dumps(data,ensure_ascii=False,indent=2)+'\n')
 for name in ['原完整工况修复版18轮复测结论20261228.md','原完整工况修复版18轮核验20261228.json','full_dense_overview.svg']:file(RESULT+'/'+name,OUT/name)
 for name in ['campaign_config.json','progress.json','campaign.log','plan.md']:file(DETAIL+'/'+name,BASE/name)
 for row in d['rows']:
  run=Path(row['run_path']);directory=BASE/'runs'/row['tag'];target=DETAIL+'/runs/'+row['tag']
  for name in ['score.json','manifest.json','phase.csv','planner_used.yaml','scans.csv.imu-delivery.json']:
   file(target+'/'+name,run/name)
  for name in ['scans.csv.imu-boundaries.json','tap.csv.truth-boundaries.json']:
   boundary_summary(target+'/'+name.replace('.json','.summary.json'),run/name)
  for name in ['result.json','imu-receiver.json','launcher.log']:file(target+'/'+name,directory/name)
  analysis=json.loads((directory/'analysis.json').read_text());events=analysis['events']
  if len(events['lines'])>32:
   events['retained_locally']=events['retained'];events['lines']=events['lines'][:16]+events['lines'][-16:];events['retained']=32
  add(target+'/analysis.summary.json',json.dumps(analysis,ensure_ascii=False,indent=2)+'\n')
  file(target+'/lifecycle.jsonl',WORK/'stage12_events'/(row['tag']+'.jsonl'))
 for name in ['verification.json','review.md']:file(DETAIL+'/checks/'+name,BASE/name)
 for name in ['unit_final.log','full_check.log']:file(DETAIL+'/checks/reused-f021273-'+name,HERE/'work/two_issue'/name)
 for name in ['run_one.py','run_all.py','analyze.py','report.py','plot.py','archive.py','verify.py']:file(DETAIL+'/validation/'+name,BASE/name)
 file(DETAIL+'/validation/probe_imu_topic.py',HERE/'work/probe_imu_topic.py')
 inputs=set('sim/worlds/'+w for w in d['config']['worlds'])|set(f'hku_super/config/super_planner_repair_{s}ms.yaml' for s in [2,4])
 for row in d['rows']:
  manifest=json.loads((Path(row['run_path'])/'manifest.json').read_text())
  for parm in manifest['parms']:
   path=Path(parm['path']);relative=path.relative_to(ROOT);assert hashlib.sha256(path.read_bytes()).hexdigest()==parm['sha256'];inputs.add(str(relative))
 for path in sorted(inputs):file(DETAIL+'/configs/'+path,ROOT/path)
 t=d['totals']
 add(DETAIL+'/README.md',f'''# 原完整地图上的修复版18轮

2026-12-28。本批源码`{d['config']['source_commit']}`，复用[接地与真值通信修复源码快照](../../../local_runtime/takeoff-input-repair-20261228/README.md)，其上一层reliability快照包含恢复逻辑与repair配置；不是新复制的一整套环境。

固定顺序：2米/秒先hex3次→rect3次→100米直道3次，再4米/秒相同顺序。原任务评分{t['task_pass']}/18通过，主机/IMU/真值及任务综合{t['combined_pass']}/18；全部尝试、失败与探针异常保留。未产生规划参考的轮次启动器验收亦FAIL，不把悬停退出说成飞完整地图。

## 配置含义

原地图和航点、原评分机体0.225米不变；当前repair规划包络0.45米，原基线0.25米。因此本批不是全部参数不变的上游复现，不能把新旧通过率差异仅归因于传感器/接地修复。扫描/IMU、噪声及配对飞控限制保持。三张实际地图、两份规划配置和本批实际飞控参数保存在configs；摘要与原manifest均有哈希。

## 本机复现入口

本机已有原生环境及工作目录。通过`run_stage12_current.sh fly`打开真实RViz；设置`STAGE12_WORLD`为三张原图之一，`STAGE12_SPEED=2`或4，`STAGE12_PLANNER_CONFIG=super_planner_repair_2ms.yaml`或4ms；真值/传感器UDP+ASYNCHRONOUS模式独立启用，两个边界诊断开关均为1。验证脚本包含本机绝对路径，记录的是这台机器的工作流，不是通用安装器。

`validation/run_all.py`/run_one.py为本次编排快照。复跑请新建独立campaign目录、写新tag和冻结配置；不要直接在已存在runs上覆盖。新增脚本未改变生产代码；先前f021273单元与完整门禁日志标为reused，未伪称本批重跑。每轮实际可见窗口、会话退出和电源模式恢复记录见lifecycle。

## 证据和保留

完整结果见[18轮结论](../原完整工况修复版18轮复测结论20261228.md)和[核验JSON](../原完整工况修复版18轮核验20261228.json)。runs含原score/manifest/phase及边界压缩摘要；analysis.summary是离线冻结坐标核验、5Hz轨迹和最多32条首尾关键恢复日志，不向在线估计喂入真值。边界summary保留全部计数/最大值/元数据，每阶段仅留最差正常事件及已捕获的全部>50ms事件，并存原件SHA256；完整原件仍在本机，summary不伪称JSON原件。

独立接收探针回调延迟与上游输入/发布/转发分别记录。不能仅凭探针337ms间隔就认定LIO或FCU也同时断流，未捕获具体原生等待对象。源码未在批次中调参，原评分不覆盖；旧矩阵与旧小方阵继续保留。完整BIN、高频CSV与环境不重复上传；本机原始日志未清理。
''')
 inventory=dict(files_before_inventory=len(entries),files=[dict(path=e['path'],bytes=len(e['content'].encode()),sha256=hashlib.sha256(e['content'].encode()).hexdigest()) for e in entries])
 add(DETAIL+'/archive_inventory.json',json.dumps(inventory,ensure_ascii=False,indent=2)+'\n')
 target=BASE/'github_entries.json';target.write_text(json.dumps(entries,ensure_ascii=False));print(json.dumps(dict(files=len(entries),bytes=sum(len(e['content'].encode()) for e in entries),payload=str(target))))


if __name__=='__main__':main()
