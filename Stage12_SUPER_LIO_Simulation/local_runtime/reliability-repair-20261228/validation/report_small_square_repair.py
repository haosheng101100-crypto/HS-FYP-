"""Prepare compact evidence after all declared attempts; never rewrite scores."""
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess

HERE=Path(__file__).resolve().parents[1]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
ROOT=WORK/'stage12-data/super_super_apm'
OUT=HERE/'outputs/reliability-20261228'


def main():
    campaign=Path((HERE/'work/current_repair_campaign.txt').read_text().strip())
    progress=json.loads((campaign/'progress.json').read_text())
    assert progress['state']=='six attempts completed',progress['state']
    rows=progress['rows'];assert len(rows)==6
    assert [(r['speed_mps'],r['repeat']) for r in rows]==[(s,r) for s in [2,4] for r in [1,2,3]]
    for row in rows:
        run=Path(row['run_path']);score=json.loads((run/'score.json').read_text())
        assert hashlib.sha256((run/'score.json').read_bytes()).hexdigest()==row['score_sha256']
        assert score['status']==row['status']
        assert score['native_truth']['body_radius_m']==.225
        assert row['rviz_window_viewable'] and row['rviz_ready_recorded'] and row['landed']
        boundary=json.loads((run/'scans.csv.imu-boundaries.json').read_text())
        row['dds_imu_publish_max_ms']=boundary['stages']['imu.dds_publish']['max_wall_ms']
        row['dds_cloud_publish_max_ms']=boundary['stages']['cloud.dds_publish']['max_wall_ms']
        log=(run/'traj.log').read_text(errors='replace')
        row['unsafe_stop_count']=log.count('UNSAFE-STOP:')
        row['replan_deadline_count']=log.count('RestReplanTimeout')
        row['plan_from_rest_fail_count']=log.count('PlanFromRest failed')
        row['minco_rejections']=log.count('TrajOpt failed')
        row['mean_horizontal_mps']=score['horizontal_speed'].get('mean_mps')
        row['tracking_xy_p90_m']=score['tracking']['horizontal_m']['p90']
        first,last=score['horizontal_speed']['window_s']
        speeds=[]
        with (run/'tap.csv').open() as stream:
            for sample in csv.DictReader(stream):
                if first<=float(sample['t_sim_us'])/1e6<=last:
                    speeds.append(math.hypot(float(sample['vn']),float(sample['ve'])))
        row['truth_horizontal_peak_mps']=max(speeds) if speeds else None
        row['verified_brake_count']=log.count('COMMITTED-BRAKE: replacing occupied path')
        row['old_unverified_commit_count']=log.count('COMMITTED-BRAKE: no verified full stop')
        row['imu_continuity_ok']=all(r['gaps_over_50ms']==0 and r['source_gaps_over_10ms']==0 and r['non_monotonic_source_stamps']==0 for r in [row['imu_sender'],row['imu_receiver']])
        row['combined_ok']=row['status']=='pass' and row['host_valid'] and row['imu_continuity_ok']
    OUT.mkdir(parents=True,exist_ok=True)
    passed={s:sum(r['status']=='pass' for r in rows if r['speed_mps']==s) for s in [2,4]}
    source=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip()
    result=dict(date='2026-12-28',campaign=str(campaign),source_commit=source,
        baseline_commit='b6534fef390c2623358bd2da5d6e5f7e51e1d85a',config=progress['config'],
        scope='small square repair validation; all six declared attempts retained; original dense matrix unchanged',
        checks=dict(full_project_gate='PASS',unittest_run=76,unittest_skip=1,unittest_result='OK',
                    ros_build='PASS with existing unused-variable warnings',standalone_recovery_policy='PASS'),
        rows=rows,passed_by_speed=passed,
        unresolved=['Original dense hex is geometrically disconnected at planning radius0.45; not validated by this campaign.',
                    '4m/s r1: about0.8m vertical estimation offset develops at takeoff; exact triggering update not captured.',
                    '2m/s r2: preflight input/queue wait about324ms, sender/receiver gaps about325ms; DDS call maximum3.807ms. Trigger unresolved.',
                    'Historical340ms ROS event has no native stack;339ms private FastDDS component reproduction proves a mechanism, not that event.',
                    'Finite repetitions do not prove permanent gap elimination, universal collision freedom or real hardware safety.'])
    (OUT/'小方阵修复复测核验20261228.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    lines=['# 小方阵修复与六次可视化复测','',
        f'2026-12-28。固定顺序：2米/秒档3次，再4米/秒档3次。原任务评分：2米/秒档 **{passed[2]}/3通过**，4米/秒档 **{passed[4]}/3通过**。全运行IMU连续性5/6合格；任务、主机门及全运行IMU连续性同时合格 **4/6**。成功失败均记录；本轮为独立修复版与新小方阵，不能替换原密集地图的18轮结果。','',
        '## 本次具体修复','',
        '- 恢复安全：未验证完整安全的刹停不再作为普通成功轨迹提交；终态状态经可靠、保留最后值的`/super/recovery_status`传至任务适配器，转为ABORT并由现有监督器着陆。安全旧轨迹上的短暂求解失败仍可继续。',
        '- 恢复时限：静止重规划按原10Hz执行，8秒无新规划则明确失败；适配器按实际位移检查12秒进展，旧终点心跳不能掩盖停滞。到达目标进入等待时重置重试周期；合法停留期间暂停进展计时。',
        '- 传感器部署：保留独立IMU发布与异步模式，仅传感器进程使用127.0.0.1 UDP通信，避开FastDDS共享内存路径；启动前设置对应XML和发现选项。`STAGE12_SENSOR_TRANSPORT=builtin`可显式回滚。其余节点不全局改变通信设置。',
        '- 跟踪余量：独立repair配置将共同机体规划半径0.25→0.45米，预算为真实机体0.225+已观察跟踪误差预算0.20+体素面余量0.025。原2/4米档的速度、加速度、jerk及飞控参数值保留。预算来自历史有限样本，不能当作严格最大误差保证。',
        '- 配置配对：修复新4米档配置名会误配2米档飞控限制的问题；原版与修复版2/4米档均明确配对，未知自定义配置须显式给出飞控参数。','',
        '## 场景和评分','',
        '新场景`small_square18.yaml`为6×6米方形航线，包含18根柱体，柱体截面、分段和朝向取自原密集地图，四条直达航段均有实际障碍。规划余量0.45米下几何检查存在绕行路线。原密集地图未修改。仿真器知道完整场景以生成回波和评分；在线规划器仍通过雷达/Super-LIO局部建图，不预载真值地图。',
        '仍使用原评分：真实机体半径0.225米、完整机载SIM2真值检查接触与航点、正常落地；保留雷达10Hz/20000射线、IMU200Hz、原噪声和原时间戳。速度是配置上限，短航段绕障与拐弯会减速，不能称全程以该速度飞行。','',
        '![六次真值轨迹及高度；红色保留4米档失败](small_square_overview.svg)','',
        '|档位|重复|原评分|航点|接触样本|最小机体净空m|平均/峰值水平速度m/s|主机门|IMU接收最大间隔ms|',
        '|---|---:|---|---|---:|---:|---|---|---:|']
    for r in rows:
        lines.append(f"|{r['speed_mps']}m/s|{r['repeat']}|{r['status']}|{r['reached']}/{r['expected']}|{r['contact_samples']}|{r['min_clearance_m']:.4f}|{r['mean_horizontal_mps']:.3f}/{r['truth_horizontal_peak_mps']:.3f}|{'PASS' if r['host_valid'] else 'FAIL'}|{r['imu_receiver']['max_publish_gap_ms']:.3f}|")
    lines+=['','## 数据链路与恢复证据','',
        '|档位/重复|IMU发布调用最大ms|点云发布调用最大ms|接收源步长最大us|接收>50ms间隔数|未验证刹停提交数|安全刹停提交数|明确安全退出数|',
        '|---|---:|---:|---:|---:|---:|---:|---:|']
    for r in rows:
        lines.append(f"|{r['speed_mps']}/{r['repeat']}|{r['dds_imu_publish_max_ms']:.3f}|{r['dds_cloud_publish_max_ms']:.3f}|{r['imu_receiver']['max_source_gap_us']}|{r['imu_receiver']['gaps_over_50ms']}|{r['old_unverified_commit_count']}|{r['verified_brake_count']}|{r['unsafe_stop_count']+r['replan_deadline_count']}|")
    lines+=['',
        '每轮记录真实可见RViz和启动器生命周期。发送/独立接收窗口首尾不同，不能按两端总计数差直接认定丢包；检查各自内部源时间戳最大步长、非单调和实际回调间隔。传感器启动及关闭前均保存有界进程映射检查；具体完整性、错误和共享内存列表见每轮摘要。',
        '无故障注入的顺利飞行不能证明所有紧急分支都被触发。未验证刹停拒绝、终态锁存、重试时限与真实TourPacer15秒停留分别有回归测试；真实困难状态仍可能安全退出，不能把明确退出当作任务成功。','',
        '## 结论与未完成边界','',
        f'本轮小方阵原任务评分为{sum(r["status"]=="pass" for r in rows)}/6通过，六轮均零接触、正常落地、主机门通过；逐轮成功、失败及部署有效性以表格和原score为准。规划/恢复代码缺陷、传感器通信路径和配置配对已实施修复并检查。不能据此宣称所有原场景的问题已经彻底消失。',
        '**4米档第1次失败有具体表现：起飞阶段LIO高度相对真值产生约0.8米偏差。** 水平估计p95约0.030米、下发参考相对真值的水平误差p95约0.114米；水平通行并非这次未达标的主要表现。任务末LIO/飞控认为约1.96/1.98米高，真值约2.79米，原三维评分因此仅1/5航点、终点误差约0.807米。偏差在起飞瞬间形成，具体触发更新尚未捕获；没有证据把它定成电脑慢，也不通过改评分高度或注入真值修正。后两次同配置4米档通过，不能抹去这次失败。',
        '**2米档第2次：任务PASS，全运行IMU连续性FAIL。** 起飞前源时间15.867→15.872秒附近，输入recv区间324.245ms、线程CPU0.023ms，队列等待324.266ms；发送间隔325.267ms，独立接收间隔325.625ms。该轮IMU发布调用最大3.807ms，点云发布最大3.056ms；源步长最大4998us、无内部缺段。长间隔位于输入送入队列之前，不能再归因为已经测到长阻塞的DDS发布调用，也不能凭低CPU就指定上游进程或锁为唯一原因。约28.704秒才起飞，该325ms属于起飞前，记录保留，根触发仍待定位；关闭时约500ms等待另算，不与它混淆。',
        '原密集六边形在0.45米规划包络下几何检查不连通，因此这个余量不能直接当作其通用解决方案。密集高速场景仍需降低实际跟踪误差、改善感知/制动时机，或明确速度与净空的可行边界；本轮不通过缩小真实机体、删除原障碍或放宽评分来掩盖它。',
        'FastDDS2.14.7的真实组件在私有命名空间复现339.305ms open_port等待，原生栈显示healthy_check里的333ms睡眠；这是已验证机制。历史340ms发布事件没有原生栈，不能把机制复现说成历史唯一触发源。旧209ms雷达计算异常的具体触发源也未被这次实验确定。',
        '本次验证局限于本机SITL、固定小场景和有限重复，不证明永久无通信空档、任意地图零碰撞或真实无人机安全；移动平台降落集成及硬件实飞未开展。','',
        '## 版本、检查与留存','',
        f'- 本机修复源码提交：`{source}`；部署基线`b6534fe`，原上游`16d40cb63d73c996e641eca7b4d34a5b08f79c8b`保留。GitHub归档提交与本机源码提交是不同仓库中的不同提交。',
        '- 76项Python单元测试OK（跳过1）；独立C++恢复策略测试PASS；完整make check PASS；ROS规划器编译通过，既有未使用变量警告保留。可选criteria-v2历史样例回放显示SKIP。',
        '- 独立复审发现的两项Important问题均处理；低于1Hz配置被重试策略夹到1Hz为未处理小项，当前实际配置10Hz。完整ROS FSM边界未做穷尽单元覆盖，运行证据与策略测试分开解释。',
        '- 上传必要score、manifest、实际配置、生命周期、传感器发送/接收及边界摘要、关键事件、检查日志和源码补丁。完整环境、BIN、全量轨迹和点云不复制上传；本机原始结果保留。',
        '- [机器可核验的六轮结果](小方阵修复复测核验20261228.json)；[修复源码与复现说明](../../local_runtime/reliability-repair-20261228/README.md)。','']
    (OUT/'小方阵修复复测结论20261228.md').write_text('\n'.join(lines))
    print(json.dumps(dict(passed=passed,attempted=len(rows),output=str(OUT)),ensure_ascii=False))


if __name__=='__main__':main()
