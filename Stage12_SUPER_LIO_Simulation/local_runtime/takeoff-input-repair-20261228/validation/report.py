"""Evidence-first report; every declared attempt retained, no baseline scores changed."""
from pathlib import Path
import hashlib,json,re,subprocess,sys
HERE=Path(__file__).resolve().parents[2]
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
OUT=HERE/'outputs/takeoff-input-20261228'
sys.path.insert(0,str(Path(__file__).parent))
from analyze_case import analyze

TAGS=[f'trace-input-before-20261228-r{i}' for i in [1,2,3]]+['ground-fixed-20261228-2ms-r1']+[f'takeoff-fixed-20261228-{speed}ms-r{rep}' for speed,rep in [(2,1),(4,1),(4,2),(4,3)]]


def main():
 OUT.mkdir(parents=True,exist_ok=True);rows=[]
 for tag in TAGS:
  directory=HERE/'work/two_issue/runs'/tag
  result=json.loads((directory/'result.json').read_text());assert result['state']=='completed',tag
  run=Path(result['run_path']);analysis=directory/'analysis.json'
  if not analysis.exists():analysis.write_text(json.dumps(analyze(run),ensure_ascii=False,indent=2)+'\n')
  a=json.loads(analysis.read_text());score=json.loads((run/'score.json').read_text())
  assert score==a['original_score'];assert score['native_truth']['body_radius_m']==.225
  assert result['rviz_window_viewable'] and result['rviz_ready_recorded'] and result['landed']
  b=result['truth_boundaries'];s=result['imu_sender'];r=result['imu_receiver']
  sensor_ok=all(x['gaps_over_50ms']==0 and x['source_gaps_over_10ms']==0 and x['non_monotonic_source_stamps']==0 for x in [s,r])
  health=result['health'];m=re.search(r'flight_rtf=([0-9.]+).*cast_p50_ms=([0-9.]+) cast_max_ms=([0-9.]+) skipped=(\d+) coverage=(\d+)/(\d+)',health);assert m,tag
  rtf,p50,maxcast,skips,covered,expected=m.groups()
  host=.98<=float(rtf)<=1.02 and float(maxcast)<=100 and int(skips)<=20 and covered==expected
  truth_ok=b['input']['max_gap_ms']<=50 and b['fanout']['max_gap_ms']<=50
  row={k:result[k] for k in ['tag','speed_mps','role','status','reached','expected','landed','contact_samples','min_clearance_m','mean_horizontal_mps','source_commit','source_hashes','rviz_window_viewable','rviz_ready_recorded','run_path','health']}
  row.update(ground=a['ground'],height_error=a['lio_height_error'],takeoff_error=a['takeoff_first_five_seconds'],final_lio_height_error_m=a['final_lio_error_m'],peak_horizontal_mps=a['truth_peak_horizontal_mps'],
   source_max_step_us=a['raw_source_max_gap_us'],source_non_monotonic=a['raw_source_non_monotonic'],host_valid=host,
   imu_sender_max_ms=s['max_publish_gap_ms'],imu_receiver_max_ms=r['max_publish_gap_ms'],sensor_continuity_ok=sensor_ok,
   truth_input_max_ms=b['input']['max_gap_ms'],truth_fanout_max_ms=b['fanout']['max_gap_ms'],truth_odom_publish_max_ms=b['stages']['truth.odom_publish']['max_wall_ms'],
   truth_work_max_ms=b['stages'].get('truth.loop_work',{}).get('max_wall_ms'),truth_chain_ok=truth_ok,
   truth_runtime=b['metadata'],fanout_failures=b['fanout'].get('failures'),
   combined_ok=result['status']=='pass' and host and sensor_ok and truth_ok,
   score_sha256=hashlib.sha256((run/'score.json').read_bytes()).hexdigest(),
   analysis=str(analysis),receiver_path=str(directory/'imu-receiver.json'),launcher_path=str(directory/'launcher.log'))
  rows.append(row)
 final=rows[4:];assert len(final)==4
 old=ROOT/'.runs/missionA-repair-small-20261228-144336-4ms-r1-01-01'
 old_analysis=analyze(old)
 (OUT/'historical_failed_4ms_analysis.json').write_text(json.dumps(old_analysis,ensure_ascii=False,indent=2)+'\n')
 capture=rows[3];events=json.loads((Path(capture['run_path'])/'tap.csv.truth-boundaries.json').read_text())
 focused=dict(tag=capture['tag'],source_time_s=.369852,metadata=events['metadata'],input=events['input']['largest'][0],fanout=events['fanout']['largest'][0],
  stages={k:v['largest'][0] for k,v in events['stages'].items() if k in ['truth.odom_publish','truth.publish','truth.loop_work']},
  limit='Sensor subscriber had not started recording; this is an upstream truth/fanout event, not a measured downstream IMU gap in this sortie. Historical325ms native stack absent.')
 (OUT/'truth_publish_capture.json').write_text(json.dumps(focused,ensure_ascii=False,indent=2)+'\n')
 source=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
 data=dict(date='2026-12-28',source_commit=source,previous_source_commit='e3ff71b3693b5a5264eaba53d6b644cd9d73bc63',previous_public_commit='49af6023bbe758dcea8735dd519af44d708bfb76',
  scope='small_square18.yaml; exact declared schedules retained separately; no original dense-matrix scores overwritten',
  schedule=dict(original_physics=[2,4,2],ground_only=[2],both_repairs=[2,4,4,4]),rows=rows,
  final=dict(attempts=4,task_pass=sum(r['status']=='pass' for r in final),combined_pass=sum(r['combined_ok'] for r in final),max_height_error_m=max(r['height_error']['abs_max_m'] for r in final),
    max_receiver_gap_ms=max(r['imu_receiver_max_ms'] for r in final),max_truth_input_gap_ms=max(r['truth_input_max_ms'] for r in final),max_truth_odom_publish_ms=max(r['truth_odom_publish_max_ms'] for r in final)),
  checks=dict(unit='91 tests OK, skipped1',full_project_gate='see checks/full_check.log',actual_contact_harness='45 checks; old27fail,patched0fail'),
  unresolved=['Historical325ms event has no truth wall boundary/native stack; cannot assert same exact lock as new331ms publication event.',
   'Exact native waiting object of331ms odometry publication not captured; DDS lock, scheduler/GIL details remain open.',
   'Old shared input physics defect is proven; failed-only LIO floor association/lock sequence not individually instrumented.',
   'Finite small-square repetitions do not validate original dense scenarios or prove permanent absence of gaps/collisions.'])
 (OUT/'起飞高度与输入空档修复核验20261228.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
 f=data['final'];lines=['# 起飞高度与输入空档：定位、修复和可视化复测','',
 f'2026-12-28。最终双修版本固定先2米/秒1轮，再4米/秒3轮：原任务评分 **{f["task_pass"]}/4通过**，任务、主机门、IMU连续性和真值转发连续性同时合格 **{f["combined_pass"]}/4**。本次三轮原地面诊断、一轮仅接地修复以及四轮双修复测共8次，全部记录、全部RViz实际可见；没有用后续PASS替换早先异常或历史失败。','',
 '## 明确结论','',
 '1. **发现并修复了仿真物理接地缺陷。** `on_ground()`的1mm容差本是接地分类，但被用于积分后的位置钳位：飞行器向上加速时，位置仍被钳在地面，向上速度却继续累积。旧失败轮隐藏了约0.301米积分位移，位置与IMU运动学不一致；该缺陷在成功轮同样存在。修复只用同一实际浮点接触面作几何比较和钳位，不改LIO滤波、噪声、目标高度或原评分。','',
 f'2. **实际抓到并修复了上游真值ROS发布拖住原始转发的部署路径。** 在仅接地修复轮中，真值里程计发布调用330.907ms（线程CPU0.385ms），同一循环本地工作331.697ms、原始接收间隔331.733ms、转发间隔335.755ms；源时间戳仍连续833us。真值ROS发布与下一次原始接收/转发共用主循环，因此该发布区间确实延迟后续转发。仅真值进程改用127.0.0.1 UDP及异步发布，传感器、规划、飞控各进程的原配置继续分别生效。最终四轮真值发布最大 **{f["max_truth_odom_publish_ms"]:.3f}ms**，真值输入最大 **{f["max_truth_input_gap_ms"]:.3f}ms**。','',
 '**归因边界必须保留：** 新331ms发生在源时间0.370秒附近，传感器订阅端当时尚未开始记录，因此不能说这一轮IMU接收端也测到了该空档。此前325ms事件缺少truth边界和原生堆栈，不能认定与新事件是同一个锁；新事件的具体原生等待对象也未捕获。低线程CPU支持调用区间主要不是本线程算力消耗，不能凭它排除调度/GIL等细节。这些证据不支持把问题笼统归为“电脑配置不够”。','',
 '## 最终双修版本逐轮结果','',
 '|档位/重复|原评分|航点|接触样本|最小机体净空m|高度误差最大cm|实际平均/峰值速度m/s|IMU接收最大ms|真值输入最大ms|主机门|',
 '|---|---|---|---:|---:|---:|---|---:|---:|---|']
 for r in final:
  lines.append(f'|{r["speed_mps"]}/{r["tag"].split("-r")[-1]}|{r["status"]}|{r["reached"]}/{r["expected"]}|{r["contact_samples"]}|{r["min_clearance_m"]:.4f}|{100*r["height_error"]["abs_max_m"]:.2f}|{r["mean_horizontal_mps"]:.3f}/{r["peak_horizontal_mps"]:.3f}|{r["imu_receiver_max_ms"]:.3f}|{r["truth_input_max_ms"]:.3f}|{"PASS" if r["host_valid"] else "FAIL"}|')
 lines+=['',f'四轮首次起飞检查的隐藏向上位移均为0。高度误差最大 **{100*f["max_height_error_m"]:.2f}厘米**；IMU独立接收最大 **{f["max_receiver_gap_ms"]:.3f}ms**。各轮正常落地；实际通信环境和有界共享内存映射检查见逐轮JSON，不能只凭环境变量认定传输已生效。速度是配置上限，绕障、拐弯会减速，不称全程恒速4米/秒。','',
 '图示按10Hz降采样；表中最大误差使用完整LIO样本计算，因此可能高于曲线显示的峰值。','',
 '![历史高度失败与最终四轮高度误差](takeoff_height_comparison.svg)','',
 '高度比较仅使用原有冻结的起飞前坐标变换R_WL/t_WL，离线对照真值；没有逐航段拟合、在线注入真值或修改估计高度。主机门保持原阈值：飞行RTF0.98–1.02、raycast最大100ms、跳帧不超过20且扫描窗口覆盖完整。IMU与真值连续性分别检查：回调/输入间隔50ms上限，IMU内部源步长不超过10ms且不倒退；这只是本项目有限试验的门限。','',
 '## 修复前与中间诊断均保留','',
 '|阶段/轮次|速度档|原评分|真值输入最大ms|转发最大ms|里程计发布最大ms|接收IMU最大ms|隐藏积分位移m|',
 '|---|---:|---|---:|---:|---:|---:|---:|']
 for i,r in enumerate(rows[:4]):
  lines.append(f'|{"原地面诊断"+str(i+1) if i<3 else "仅接地修复，抓到发布阻塞"}|{r["speed_mps"]}|{r["status"]}|{r["truth_input_max_ms"]:.3f}|{r["truth_fanout_max_ms"]:.3f}|{r["truth_odom_publish_max_ms"]:.3f}|{r["imu_receiver_max_ms"]:.3f}|{r["ground"]["hidden_upward_travel_m"]:.6f}|')
 lines+=['',
 '三轮原地面诊断按[2,4,2]固定顺序，均任务通过，未复现325ms。仅接地修复轮任务也通过，但上游发布阻塞照实标记为真值链路不合格，不能写成全链路验收通过。退出时接收socket约500ms的静默超时单列，不作为活跃输入空档。原6轮中的4米第1轮高度失败、2米第2轮325ms异常，仍见[此前六轮记录](小方阵修复复测结论20261228.md)，原评分未重算/覆盖。','',
 '## 代码、验证和复现','',
 '- 接地补丁：`sim/patches/ardupilot-ground-contact.patch`，由`setup/patch_ardupilot_tap.sh`登记并校验签名；保留原`on_ground()`分类及其加速度处理，仅物理钳位改为同一represented plane。home584米时原面为0.0999755859375米；旧释放阈值约1.2298m/s，与实际1.229242→1.231987跨越相符。新首次2mm离地速度约0.052m/s。',
 '- `check_sitl_ground_contact.py`从锁定AP实际源加实际补丁提取接触前缀及NO_MOVEMENT分支，隔离C++桩检查home0/100/584、地面偏移0/+0.025/-0.04、静止接触、下降穿透、0.5mm离地、微小上升与700步积分及接触时速度/姿态处理。45项：旧代码27失败、补丁0失败。它不是整机动力学测试；完整集成另由四轮真实SITL检查。',
 '- 旧真实tap的窄起飞检查为RED：隐藏位移0.301458米；修后四轮为GREEN：0。该检查限首次离地前、速度>0.1m/s的原故障，不泛称全程运动学证明。原失败轮约0.8米持久偏差具体floor关联/锁定更新未逐帧记录；共有输入物理缺陷已经直接证实并修复。',
 '- 真值进程由`truth_transport.py`在ROS初始化前设置独立通信模式；`STAGE12_TRUTH_TRANSPORT=builtin`完整保留继承环境作为回滚。传感器仍由`STAGE12_SENSOR_TRANSPORT`独立控制；没有修改全局网络或其他节点。异步发送不是所有未来调用都必定无等待的承诺。',
 '- `STAGE12_TRUTH_BOUNDARY_DIAGNOSTICS=1`启用有界观测：收包/解析/统计/CSV/ROS/TF/spin、整个本地循环工作、独立输入/成功转发边界、线程CPU/TID和失败errno。默认关闭，内存保留最差8项，退出写摘要；端口、缓冲、有效环境及映射均记录。诊断打开会产生测量开销，所有诊断版本和源文件哈希分别存档。',
 '- 单元91项OK、跳过1项；实际接地RED/GREEN、真值配置RED/GREEN、完整无飞行门禁和复审记录见[checks](takeoff-input/checks)。原机体评分半径0.225米、repair规划半径0.45米、场景、雷达10Hz/20000射线、IMU200Hz和噪声均保持。',
 f'- 本机源码提交`{source}`；ArduPilot固定`dbe792162d06cab66c3475fd5556bf7a120f119e`。每轮实际AP二进制哈希、源码哈希、评分哈希、原manifest、独立接收与实际可视化生命周期见[核验JSON](起飞高度与输入空档修复核验20261228.json)及[takeoff-input/runs](takeoff-input/runs)。','',
 '## 仍未完成的范围','',
 '本轮已修两个有直接证据的部署/物理输入缺陷，并验证有限四轮小方阵；不能说整个第十二阶段、原密集地图或真实硬件已经全部成功。原密集六边形在0.45米包络下几何不连通，原高速矩阵仍需独立方案与复测；本轮没有为了通过而移除障碍、放宽评分或改原结果。历史325/340ms具体原生锁、一次209ms雷达慢帧的唯一触发源仍未证实。','',
 '只上传关键评分、边界摘要、降采样图表、必要补丁与复现入口；完整环境、二进制和高频全轨迹不重复上传。本机原始航次保留，未清理旧成果。']
 (OUT/'起飞高度与输入空档修复复测结论20261228.md').write_text('\n'.join(lines)+'\n')
 print(json.dumps(data['final'],ensure_ascii=False))


if __name__=='__main__':main()
