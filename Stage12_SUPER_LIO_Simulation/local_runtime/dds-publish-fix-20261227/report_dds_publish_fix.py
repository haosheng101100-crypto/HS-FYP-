"""Collect bounded DDS publication evidence without rewriting historical scores."""
import hashlib
import json
from pathlib import Path
import re
import subprocess

HERE=Path(__file__).resolve().parents[1]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT=WORK/'stage12-data/super_super_apm'
cases=[
 ('imu-boundary-r1-20261225','synchronous blocked-call reproduction','IMU边界诊断r1接收20261225.json','IMU边界诊断r1-20261225.log'),
 ('imu-async-r1-20261227','explicit asynchronous candidate','IMU异步发布r1接收20261227.json','IMU异步发布r1-20261227.log'),
 ('imu-sync-control-20261227','synchronous rollback, no long gap reproduced','IMU同步对照接收20261227.json','IMU同步对照20261227.log'),
 ('imu-async-default-20261227','default asynchronous validation','IMU异步默认接收20261227.json','IMU异步默认验证20261227.log')]
rows=[]
for tag,role,receiver_name,launcher_name in cases:
    run=ROOT/'.runs'/('missionA-'+tag+'-01-01')
    score=json.loads((run/'score.json').read_text())
    boundary=json.loads((run/'scans.csv.imu-boundaries.json').read_text())
    producer=json.loads((run/'scans.csv.imu-delivery.json').read_text())
    receiver=json.loads((HERE/'outputs'/receiver_name).read_text())
    log=(HERE/'work'/launcher_name).read_text(errors='replace')
    health=next((s.strip() for s in log.splitlines() if 'health:' in s),'')
    events=[json.loads(s) for s in (WORK/'stage12_events'/(tag+'.jsonl')).read_text().splitlines()]
    assert any(e['event']=='rviz_ready' for e in events)
    assert sum(e['event']=='flight_started' for e in events)==1
    traj=(run/'traj.log').read_text(errors='replace')
    rows.append(dict(tag=tag,role=role,run_path=str(run),receiver_path=str(HERE/'outputs'/receiver_name),
        launcher_path=str(HERE/'work'/launcher_name),mission_score=score['status'],
        waypoints=score['waypoints']['reached'],expected_waypoints=score['waypoints']['expected'],
        landed=score['land_phase_done'],native_contact_samples=score['native_truth']['contact_samples'],
        native_min_clearance_m=score['native_truth']['minimum_m'],
        score_sha256=hashlib.sha256((run/'score.json').read_bytes()).hexdigest(),
        mode_metadata=boundary['metadata'],max_dds_publish_ms=boundary['stages']['imu.dds_publish']['max_wall_ms'],
        worst_dds_publish=boundary['stages']['imu.dds_publish']['largest'][:2],
        max_cloud_publish_ms=boundary['stages']['cloud.dds_publish']['max_wall_ms'],
        producer=producer,receiver=receiver,health=health,
        rviz_ready_recorded=True,planner_timeout_logs=traj.count('Replan over time('),
        recorder_hardening_after_flight=True))
gate=(HERE/'work/IMU发布修复完整回归20261227.log').read_text()
assert gate.rstrip().endswith('GATE: PASS')
assert rows[0]['max_dds_publish_ms']>600
assert all(r['max_dds_publish_ms']<50 and r['receiver']['gaps_over_50ms']==0 for r in rows[1:])
assert rows[-1]['receiver']['max_source_gap_us']==4998
assert rows[-1]['receiver']['source_gaps_over_10ms']==0
fixed=['hku_super/super_planner/src/super_core/super_planner.cpp',
       'hku_super/config/super_planner_sitl_2ms.yaml','hku_super/config/super_planner_sitl_4ms.yaml',
       'sim/src/raycast.py','calib/calib.json','scripts/score_sitl.py']
unchanged={p:subprocess.run(['git','diff','--quiet','HEAD','--',p],cwd=ROOT).returncode==0 for p in fixed}
assert all(unchanged.values())
data=dict(date='2026-12-27',scope='sensor-process publication blocking interval and scoped asynchronous mitigation',
    original_340ms_native_stack_available=False,exact_dds_internal_wait_object='not captured',
    scheduling_vs_internal_wait_fully_distinguished=False,
    confirmed_observation='long wall-time intervals inside IMU ROS publish call, low thread CPU, no corresponding raycast or GC peak',
    deployment_change='sensor process only: default ASYNCHRONOUS FastDDS publication; SYNCHRONOUS/AUTO explicit override',
    latest_sync_control_reproduced_long_gap=False,permanent_cure_claim=False,
    default_sensor_publication_mode='ASYNCHRONOUS',boundary_diagnostics_default=0,
    core_math_config_scoring_unchanged=unchanged,full_gate_pass=True,
    review=dict(important_findings_closed=True,probe_tests=5,shutdown_tests=3,
                snapshot_frozen_before_serialization=True,optional_cleanup_preserves_primary_error=True),
    explicit_async_first_run_lacks_source_gap_fields=True,rows=rows)
(HERE/'outputs/IMU发布阻塞修复核验20261227.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
lines=['# IMU发布长等待定位与异步部署修复','',
 '2026-12-27。接续原第三次起飞前约340ms空档。只处理仿真部署，不改SUPER、飞控、传感器数学或原评分。','',
 '## 已证实与未证实','',
 '**已把复现出的长耗时定位到IMU的ROS发布调用区间；已将传感器进程默认改为FastDDS异步发布，并完成真实收发与完整回归。** 同步诊断运行中，该调用墙钟670.532ms、331.345ms，而线程CPU仅0.244ms、0.090ms；点云发布最大0.322ms、GC最大约0.07ms，IMU排队/计算没有对应长峰值。接收线程在同段也出现665ms间隔。平均200Hz会把这种停顿后的积压补发掩盖掉。','',
 '**边界仍需保留：没有原340ms那次的原生调用栈，也没有抓到DDS内部具体等待对象。** 墙钟与线程CPU只能说明发布包装区间变长且算术CPU开销很低，不能单独完全区分内部等待与线程失调度。最新同步回滚一轮也没有复现，说明触发具有间歇性；不能将两次异步正常等同于永久根治，更不能指定某个DDS锁、固件操作或硬件性能不足为最终触发原因。','',
 '当前具体处理是减少同步发送路径阻塞应用线程的风险，而不是放宽验收门限或补造IMU。旧340ms空档、旧209ms雷达异常及原任务评分全部保留。','',
 '## 部署修改','',
 '- 仅在传感器RosOut初始化ROS前设置本进程RMW_FASTRTPS_PUBLICATION_MODE=ASYNCHRONOUS，稳定入口也记录对应传感器选项；没有向规划器或飞控全局导出该RMW变量。',
 '- STAGE12_SENSOR_PUBLICATION_MODE=SYNCHRONOUS可回滚；AUTO可显式选用。保留原BEST_EFFORT、depth=10及有界IMU输入队列，不更改200Hz/10Hz、20000射线、噪声或源时间戳。',
 '- 新增源时间戳最大间隔和缺段计数，验证异步没有仅将发送停顿变成接收端内部缺段。独立接收窗口的首尾与发布端并不完全重合，不能根据计数差宣称零丢包或全流覆盖。',
 '- STAGE12_IMU_BOUNDARY_DIAGNOSTICS默认0；排查时才启用。输入、排队、计算、DDS发布只留每阶段最差8事件与摘要，热路径不写文件。统一入口同时覆盖UDP和ROS真值。','',
 '## 真实可视化证据','',
 '所有下列运行均由稳定RViz入口执行，正常LAND并解除武装。12月25日同步复现为历史证据；12月27日三次属于发布链路验证，不能与旧正式矩阵混算成功率。','',
 '|运行|IMU发布调用最大ms|发送间隔最大ms|独立接收间隔最大ms|任务原评分/航点|接触样本|',
 '|---|---:|---:|---:|---|---:|']
for r in rows:
    lines.append(f'|{r["tag"]}|{r["max_dds_publish_ms"]:.3f}|{r["producer"]["max_publish_gap_ms"]:.2f}|{r["receiver"]["max_publish_gap_ms"]:.2f}|{r["mission_score"]}，{r["waypoints"]}/{r["expected_waypoints"]}|{r["native_contact_samples"]}|')
lines+=['',
 '默认异步验证的独立接收最大间隔13.39ms，源时间戳最大步长4998us，无超过10ms的源缺段；发送端最大间隔12.62ms。显式异步首轮尚未增加源间隔字段，所以只能证明其墙钟接收没有50ms以上空档，不补造该轮缺段统计。','',
 '**传感器数据链路验证正常不代表任务通过。** 新三轮原任务都FAIL：两轮完成8/8但接触，默认验证1/8且反复接触后中止着陆。它们全部保留，不通过修改算法、安全半径、时限或评分来变绿。剩余避障余量、跟踪偏差、恢复/规划停滞仍需按原算法真实表现分析。','',
 'input.recv或queue_wait在关闭输入后可能出现约500ms超时；这属于等待结束，不等于已经发布的IMU流存在500ms缺口。判断流连续性使用相邻实际输入/发送/接收间隔及源时间戳，而不把关闭期等待调用混为飞行故障。','',
 '## 回归与复审','',
 '5项边界观测、2项发布模式、2项源连续性、4项独立队列、3项清理、3项既有扫描诊断检查和完整make check通过。可选criteria-v2存档回放无预期样例显示SKIP；既有YAML读取ResourceWarning保留，故意制造诊断存储失败的测试会输出预期WARNING。','',
 '复审发现并修好两项诊断边界：ROS真值入口也要计入输入间隔；关闭时工作线程可能尚未结束，诊断必须冻结更新并制作独立快照，不能在JSON序列化时被新增阶段打断。锁不覆盖被测函数或文件IO，诊断收尾异常只警告，不覆盖主故障。新增相关测试先失败再通过；独立复审重跑5项probe与3项shutdown全部通过。','',
 '可视化飞行在最后的诊断接线/快照清理加固之前完成；加固不更改发布方式、传感器数学、源样本或飞控，之后重新完成全套回归和复审。原manifest不回填；较早运行未记录新模式字段的，以当轮边界元数据补证。','',
 '完整证据见核验JSON、各轮score/manifest/phase/scans、边界与接收摘要、回归日志和累计补丁。只归档关键证据；BIN、完整轨迹、点云与环境不复制。','',
 'FastDDS 8.4.4默认同步及环境变量选择依据：[participant.cpp](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_shared_cpp/src/participant.cpp)、[publisher.cpp](https://github.com/ros2/rmw_fastrtps/blob/8.4.4/rmw_fastrtps_cpp/src/publisher.cpp)。源码支持模式配置语义，不是本次底层阻塞对象的证明。','']
(HERE/'outputs/IMU发布阻塞定位与部署修复结论20261227.md').write_text('\n'.join(lines))
patch=subprocess.run(['git','diff','HEAD','--','sim/src/lidar_imu.py','scripts/write_manifest.py'],cwd=ROOT,capture_output=True,text=True,check=True).stdout
for name in ['imu_delivery.py','imu_boundary_probe.py','scan_diagnostics.py','raycast_cpu_pulse.py']:
    r=subprocess.run(['git','diff','--no-index','--','/dev/null','sim/src/'+name],cwd=ROOT,capture_output=True,text=True)
    assert r.returncode==1;patch+=r.stdout
p=HERE/'outputs/传感器发布部署累计修复20261227.patch';p.write_text(patch)
subprocess.run(['git','apply','--reverse','--check',str(p)],cwd=ROOT,check=True)
print(json.dumps(dict(full_gate_pass=True,default_dds_max_ms=rows[-1]['max_dds_publish_ms'],
    default_rx_max_ms=rows[-1]['receiver']['max_publish_gap_ms'],cases=len(rows),all_scores_retained=True)))
