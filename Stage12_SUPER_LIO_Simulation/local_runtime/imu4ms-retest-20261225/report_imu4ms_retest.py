"""Report all three declared flights without changing any original score."""
import csv
import json
from pathlib import Path
import shutil

HERE=Path(__file__).resolve().parents[1]
out=Path((HERE/'work/current_imu4ms_campaign.txt').read_text().strip())
progress=json.loads((out/'progress.json').read_text())
rows=progress['rows']
assert len(rows)==3 and {r['repeat'] for r in rows}=={1,2,3}
assert all(r['landed'] and r['rviz_window_viewable'] and r['manifest_mode_valid'] for r in rows)
for row in rows:
    run=Path(row['run_path'])
    original=json.loads((run/'score.json').read_text())
    assert row['status']==original['status']
    phases=list(csv.DictReader((run/'phase.csv').open()))
    start=float(next(p['t_sim_us'] for p in phases if p['phase']=='leg1'))
    end=float(next(p['t_sim_us'] for p in phases if p['phase']=='land'))
    speed=[]
    with (run/'tap.csv').open() as handle:
        for p in csv.DictReader(handle):
            if start<=float(p['t_us'])<=end:
                speed.append((float(p['vn'])**2+float(p['ve'])**2)**.5)
    speed.sort()
    row['actual_horizontal_speed_max_mps']=max(speed) if speed else None
    row['actual_horizontal_speed_p95_mps']=speed[min(len(speed)-1,int(len(speed)*.95))] if speed else None
    row['score_sha256']=__import__('hashlib').sha256((run/'score.json').read_bytes()).hexdigest()
    worst=row['imu_receiver']['largest_gaps']
    takeoff=float(next(p['t_sim_us'] for p in phases if p['phase']=='takeoff'))
    row['imu_large_gap_before_takeoff']=all(g['after_source_us']<takeoff for g in worst if g['gap_ms']>50)
    row['takeoff_source_us']=takeoff
passes=sum(r['combined_acceptance_pass'] for r in rows)
old_path=HERE/'outputs/4米每秒修复后复测20261225.json'
old=json.loads(old_path.read_text())
data=dict(campaign=progress['campaign'],scope='post-IMU-isolation 4m/s profile, three same-map visible repeats',
    planned=3,attempted=3,mission_score_passes=sum(r['status']=='pass' for r in rows),
    combined_acceptance_passes=passes,failed=3-passes,
    host_valid_runs=sum(r['host_valid'] for r in rows),
    imu_delivery_valid_runs=sum(r['imu_delivery_valid'] for r in rows),
    config=progress['config'],rows=rows,previous_same_map_campaign=old['campaign'],
    previous_same_map_score_passes=old['passed'],original_matrix_unchanged=True,
    all_attempts_retained=True,deliberate_fault_injection=False,
    inference_limit='small non-paired sample; cannot attribute score change exclusively to IMU fix',
    recorder_note=str(out/'recorder_note.md'))
geometry=json.loads((HERE/'outputs/IMU修复后4米每秒几何诊断20261225.json').read_text())
data['offline_geometry']=geometry
data['startup_gap_audit']=json.loads((HERE/'outputs/IMU启动期空档核验20261225.json').read_text())
target=HERE/'outputs/IMU修复后4米每秒三次复测20261225.json'
target.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
columns=['repeat','status','combined_acceptance_pass','reached','expected','contact_samples','min_clearance_m',
         'raycast_max_ms','host_valid','imu_delivery_valid','mean_horizontal_mps',
         'actual_horizontal_speed_max_mps','replan_timeout_count','unverified_brake_count','unknown_block_count','no_path_count','tag']
with (HERE/'outputs/IMU修复后4米每秒三次复测20261225.csv').open('w') as handle:
    writer=csv.DictWriter(handle,fieldnames=columns,extrasaction='ignore');writer.writeheader();writer.writerows(rows)
lines=['# IMU独立发送修复后：4米/秒档三次可视化复测','',
    '2026-12-25。预先声明同一密柱六边形、原4米/秒档配置跑3次；没有按结果追加筛选。全部打开RViz，原规划、飞控、地图、标定、评分及二进制与此前核对一致。独立IMU发送开启，CPU故障脉冲关闭，BAG=0。','',
    f'**本轮综合通过 {passes}/3，未通过 {3-passes}/3。原任务评分通过 {data["mission_score_passes"]}/3；主机实时性门通过 {data["host_valid_runs"]}/3，新增IMU节奏检查通过 {data["imu_delivery_valid_runs"]}/3。**','',
    '|次数|原评分|航点|DataFlash接触样本|最小净空cm|雷达最大ms|IMU接收最大间隔ms|综合|',
    '|---|---|---|---:|---:|---:|---:|---|']
for r in rows:
    lines.append(f'|{r["repeat"]}|{r["status"]}|{r["reached"]}/{r["expected"]}|{r["contact_samples"]}|{r["min_clearance_m"]*100:.2f}|{r["raycast_max_ms"]:.3f}|{r["imu_receiver"]["max_publish_gap_ms"]:.2f}|{"通过" if r["combined_acceptance_pass"] else "未通过"}|')
lines+=['','## 具体结论','',
    f'- 相同地图和速度档，IMU修复前上午原任务评分为0/3；本轮原任务评分为{data["mission_score_passes"]}/3。加入预先声明的全运行IMU连续性检查后，本轮综合为{passes}/3。两种口径明确区分，不覆盖旧18格矩阵或旧失败。',
    '- 第3次原任务评分PASS、零接触，但起飞前源时间约15.89秒出现一次339.7ms的IMU收发空档；起飞在源时间29.42秒。飞行中没有50ms以上IMU空档，但全运行连续性检查不通过，不能把这轮写成全部部署验收通过。该空档的具体触发点仍未证实，不擅自调整线程或门限。',
    '- 主机门仍使用原实时率、100ms扫描耗时和覆盖检查，没有放宽。IMU另检查独立发送模式、线程无错误、源时间戳递增且无50ms以上发送/接收空档。两个门不等于证明所有链路延迟为零。',
    '- 三次属于小样本、非配对在线飞行；IMU与点云随机数调用交织可变，不能把所有评分变化独自归因于此次修复，不能据此宣布稳定零碰撞或总体成功率。',
    '- 这里是4米/秒参数档，实际速度受加减速、转弯、避障和停顿影响，不是全程恒速4米/秒。没有为通过降低参数档。',
    '- 历史209ms慢帧触发源仍未证实；本轮没有出现不等于该触发器已消失。','',
    '## 剩余现象与实际速度','',
    '|次数|规划超时条数|未验证完整安全制动条数|UNKNOWN阻挡条数|NO_PATH条数|实际水平均速m/s|实际水平峰值m/s|',
    '|---|---:|---:|---:|---:|---:|---:|']
for r in rows:
    lines.append(f'|{r["repeat"]}|{r["replan_timeout_count"]}|{r["unverified_brake_count"]}|{r["unknown_block_count"]}|{r["no_path_count"]}|{r["mean_horizontal_mps"]:.2f}|{r["actual_horizontal_speed_max_mps"]:.2f}|')
lines+=['','规划日志计数包含着陆阶段，不等于独立故障次数。接触样本不等于独立碰撞次数。通过样本中出现相关日志，仍应保留这些分支的局限，不能用一次或三次成功抹掉。',
    '', '## 碰撞与新发现空档的区别','',
    '第2次碰撞时，离线对齐参考净空约+8.15cm，实际对固定参考位置差约10.58cm，LIO位置误差约0.97cm；实际最小净空约−1.39cm。飞行段导航年龄P99约6.4ms、桥接延迟P99约7.57ms，1434条配对PVA指令数值差为0。现有证据支持实际跟踪偏差耗尽路径余量；不支持把这次碰撞直接归因于雷达计算慢或IMU长空档。位置差是诊断量，不能单独当作纯控制器误差或完整因果证明。',
    '', '第3次约340ms空档发生在起飞前，发送端和独立接收端记录同一对源时间戳；全程raycast最大33.791ms、完整Sensor.scan最大41.69ms，没有对应的339ms扫描计算峰值。附近有1次漏扫，内核日志查询无同期条目。现有记录尚不能区分输入分发停顿、Python调度或ROS发布阻塞等具体环节，不宣称已经找到或修好触发源。',
    '','## 数据与记录边界','',
    f'- 本机批次：{out}。完整原始数据保留在各run_path；归档只含评分、清单、阶段、扫描CSV、有限异常、IMU摘要、可视化证据和必要复现脚本。',
    '- IMU接收端独立进程仅保留间隔直方图、最差8间隔和摘要；启动发现与端点覆盖不同，不把发布/接收数量差直接等同于丢包率。',
    '- 前两轮结束时记录包装进程的非零退出码曾触发汇总误报，真实飞行及接收摘要已正常完成。修正工具收尾与字段读取后，从已有记录恢复，没有重跑或覆盖这些轮次；说明和原控制台记录一并保留。',
    '- 本报告不改SUPER算法、安全半径、约束或评分；本轮只验证部署修复后的真实表现。','']
(HERE/'outputs/IMU修复后4米每秒三次复测结论20261225.md').write_text('\n'.join(lines))
print(json.dumps(dict(passed=passes,failed=3-passes,rows=[dict(repeat=r['repeat'],status=r['status'],contacts=r['contact_samples'],min_cm=r['min_clearance_m']*100,rx_max_ms=r['imu_receiver']['max_publish_gap_ms']) for r in rows]),ensure_ascii=False,indent=2))
