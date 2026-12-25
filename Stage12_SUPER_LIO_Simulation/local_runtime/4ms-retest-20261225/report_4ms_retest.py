"""Summarize the three declared repeats; diagnose existing records offline only."""
import csv
import json
import shutil
import sys
from pathlib import Path
import numpy as np

HERE=Path(__file__).resolve().parents[1]
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from plot_sitl import load,interp,locally_aligned_reference,columns
from score_sitl import clearance_samples

out=Path((HERE/'work/current_4ms_campaign.txt').read_text().strip())
progress=json.loads((out/'progress.json').read_text())
assert len(progress['rows'])==3 and all(r['host_valid'] and r['rviz_window_viewable'] for r in progress['rows'])
analyses=[]
for row in progress['rows']:
    run=ROOT/'.runs'/f"missionA-{row['tag']}-01-01"
    data=load(run,None)
    def clearance(points):
        points=np.atleast_2d(points)
        valid=np.isfinite(points).all(axis=1)
        result=np.full(len(points),np.nan)
        if valid.any():
            a,b=clearance_samples(points[valid],data.world,data.radius)
            result[valid]=np.minimum(a,b)
        return result
    times,aligned=locally_aligned_reference(data)
    index=int(np.argmin(data.margin));time=float(data.t[data.cw][index])
    truth=interp(np.array([time]),data.t,data.p)[0]
    reference=interp(np.array([time]),data.wt,data.wire[:,:3])[0]
    local=interp(np.array([time]),times,aligned)[0]
    lio=interp(np.array([time]),data.lt,data.lp)[0]
    phases=list(csv.DictReader((run/'phase.csv').open()))
    start=float(next(p['t_sim_us'] for p in phases if p['phase']=='takeoff'))
    end=float(next(p['t_sim_us'] for p in phases if p['phase']=='land'))
    nav=columns(run/'nav.csv',['t_us','age_s'])
    nav=nav[(nav[:,0]>=start)&(nav[:,0]<=end)]
    wire=columns(run/'wire.csv',['cmd_source_us','p_l_x','p_l_y','p_l_z','v_l_x','v_l_y','v_l_z','a_l_x','a_l_y','a_l_z','cmd_rx_mono_us','wire_tx_mono_us'])
    source=columns(run/'traj.csv.cmd.csv',['t_us','x_l','y_l','z_l','vx_l','vy_l','vz_l','ax_l','ay_l','az_l'])
    _,unique=np.unique(source[:,0],return_index=True);source=source[unique]
    indices=np.searchsorted(source[:,0],wire[:,0]);selected=np.flatnonzero(indices<len(source))
    selected=selected[np.abs(source[indices[selected],0]-wire[selected,0])<1]
    result=dict(repeat=row['repeat'],tag=row['tag'],status=row['status'],
                aligned_reference_min_m=float(np.nanmin(clearance(aligned))),
                worst_time_sim_s=time,truth_min_m=float(data.margin[index]),
                reference_at_worst_m=float(clearance(reference)[0]),
                aligned_reference_at_worst_m=float(clearance(local)[0]),
                truth_to_reference_at_worst_m=float(np.linalg.norm(truth-reference)),
                lio_error_at_worst_m=float(np.linalg.norm(truth-lio)),
                nav_age_flight_p99_ms=float(np.percentile(nav[:,1],99)*1000),
                bridge_delay_p99_ms=float(np.percentile((wire[:,11]-wire[:,10])/1000,99)),
                matched_command_samples=len(selected),
                matched_pva_max_abs=float(np.max(np.abs(source[indices[selected],1:10]-wire[selected,1:10]))))
    analyses.append(result)
def clean(value):
    if isinstance(value,float) and not np.isfinite(value):return None
    if isinstance(value,dict):return {k:clean(v) for k,v in value.items()}
    if isinstance(value,list):return [clean(v) for v in value]
    return value
analyses=clean(analyses)
passed=sum(r['status']=='pass' for r in progress['rows'])
receipt=clean(dict(campaign=progress['campaign'],state=progress['state'],world='forest_hex20_dense.yaml',
                  speed_profile_mps=4,planned=3,attempted=3,passed=passed,failed=3-passed,
                  host_valid_runs=3,rviz_viewable_runs=3,original_matrix_unchanged=True,
                  config=progress['config'],rows=progress['rows'],offline_geometry=analyses))
(HERE/'outputs/4米每秒修复后复测20261225.json').write_text(json.dumps(receipt,ensure_ascii=False,indent=2)+'\n')
shutil.copyfile(out/'results.csv',HERE/'outputs/4米每秒修复后复测20261225.csv')
lines=['# 修复显示部署后的4 m/s六边形三次复测','',
       '2026-12-25。预先声明只跑同一六边形工况3次，不按是否成功追加筛选；全部RViz桌面可见。原规划配置、地图、标定、飞控、二进制与评分保持，并与12月24日同工况manifest核对。','',
       f'结果：**{passed}/3通过，{3-passed}/3失败**。3次主机实时性门均通过；新样本不替换旧18格矩阵。','',
       '|次数|评分|航点|DataFlash接触样本|最小净空cm|规划超时（全程日志）|飞行段raycast最大ms|主机门|',
       '|---|---|---|---:|---:|---:|---:|---|']
for r in progress['rows']:
    lines.append(f"|{r['repeat']}|{r['status']}|{r['reached']}/{r['expected']}|{r['contact_samples']}|{r['min_clearance_m']*100:.2f}|{r['replan_timeout_count']}|{r['raycast_max_ms']:.3f}|通过|")
lines += ['', '## 如何回答“是不是电脑慢才失败”','',
          '部署性能会影响在线计算，本轮已使用独立物理核、临时performance、静态地图单次发布、批量绘制和有限异常捕捉。但主机门通过或规划未超120ms，并不保证轨迹安全，也不保证估计与实际跟踪偏差小于路径余量。不能从4m/s失败直接推出必须换电脑。','',
          '下面用现有真值与同期位姿对齐参考作离线诊断；它不向在线算法输入真值。固定坐标偏差可能影响几何归因，因此同时列出对齐参考。','',
          '|次数|参考全程最小净空cm（对齐）|最差接触时参考净空cm（对齐）|同刻真值与固定参考位置差cm|同刻LIO位置误差cm|',
          '|---|---:|---:|---:|---:|']
def cm(v):return '无覆盖' if v is None else f'{v*100:.2f}'
for a in analyses:
    lines.append(f"|{a['repeat']}|{cm(a['aligned_reference_min_m'])}|{cm(a['aligned_reference_at_worst_m'])}|{cm(a['truth_to_reference_at_worst_m'])}|{cm(a['lio_error_at_worst_m'])}|")
lines += ['', '## 指令链路核对','', '|次数|飞行段导航年龄P99 ms|桥接接收至发出P99 ms|按源时间戳配对指令数|配对PVA最大绝对差|','|---|---:|---:|---:|---:|']
for a in analyses:
    lines.append(f"|{a['repeat']}|{a['nav_age_flight_p99_ms']:.2f}|{a['bridge_delay_p99_ms']:.2f}|{a['matched_command_samples']}|{a['matched_pva_max_abs']:.6f}|")
lines += ['', '配对记录中没有指令数值改写。并非每条源消息均可录制配对，不对未配对样本作绝对保证；P99也不代表没有个别更长延迟。']
lines += ['', '位置差是诊断量，不是单独控制器误差；与参考净空的大小比较不构成完整因果证明。接触样本不等于独立碰撞次数。规划超时计数包含着陆阶段，不能当作所有求解的平均速度。','',
          '## 范围与后续口径','',
          '- 这里只复测一张六边形地图，不能替代三地图正式矩阵，也不把三次样本比例当成总体成功概率。',
          '- 显示CPU负担修复有受控证据；新旧飞行受在线建图和调度影响，三次结果不能独自证明成功率变化完全由显示修复造成。',
          '- 保留原评分与所有失败，没有为了通过调半径、降速度档、延长任务门限或改算法。',
          '- 原209ms异常不因本轮未复现而改成“已解决”。',
          f'- 原始批次：`{out}`。逐轮score、manifest、真值、轨迹和有限异常记录在JSON列出的本机路径；只归档轻量证据。','']
(HERE/'outputs/4米每秒修复后复测结论20261225.md').write_text('\n'.join(lines))
print(json.dumps(dict(passed=passed,failed=3-passed,analyses=analyses),ensure_ascii=False,indent=2))
