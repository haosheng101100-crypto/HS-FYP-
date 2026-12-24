#!/usr/bin/env python3
"""Visible native SITL campaign. Run once in the physical Ubuntu desktop terminal."""
import argparse
import csv
import datetime
import json
import os
from pathlib import Path
import re
import shutil
import signal
import statistics
import subprocess
import sys

WORK = Path(__file__).resolve().parent
REPO = WORK / "stage12-data/super_super_apm"
WORLDS = ("forest_hex20_dense.yaml", "forest_rect14x10_dense.yaml", "corridor8x100_dense.yaml")
DIAG = "stage12_diag_open.yaml"
DIAGNOSTICS = [(DIAG, 2), (DIAG, 4), (WORLDS[0], 2), (WORLDS[0], 4)]
NATIVE_PCORE = {
    "SIM_CORES":"0-3", "SENSOR_CORES":"4-5", "LIO_CORES":"6-9",
    "PLANNER_CORES":"10-11", "BRIDGE_CORES":"3", "AUX_CORES":"16-19",
    "STAGE12_VIS_CORES":"12-15",
}
FORMAL = [(world, speed, r) for world in WORLDS for r in range(1, 4) for speed in (2, 4)]
FIELDS = ("kind", "world", "speed_mps", "repeat", "tag", "exit_code", "status",
          "reached", "expected", "waypoint_pct", "landed", "contact_samples",
          "min_clearance_m", "duration_s", "mean_horizontal_mps", "flown_m",
          "tracking_p90_m", "minco_rejections", "replan_timeout_count", "replan_timeout_mean_s", "abort_reason", "run_path")

def pathget(d, *keys):
    for key in keys:
        if not isinstance(d, dict): return None
        d = d.get(key)
    return d

def read_result(run, row):
    row = dict(row, run_path=str(run))
    try:
        d = json.loads((run / "score.json").read_text())
    except (OSError, ValueError):
        return dict(row, status="unscored")
    n, total = pathget(d, "waypoints", "reached"), pathget(d, "waypoints", "expected")
    window = d.get("window_s")
    score_status=d.get("status")
    if score_status not in ("pass", "fail"): score_status="unscored"
    row.update(status=score_status, reached=n, expected=total,
               waypoint_pct=100*n/total if isinstance(n, int) and total else None,
               landed=d.get("land_phase_done"),
               contact_samples=pathget(d, "native_truth", "contact_samples"),
               min_clearance_m=pathget(d, "native_truth", "minimum_m"),
               duration_s=window[1]-window[0] if isinstance(window,list) and len(window)==2 else None,
               mean_horizontal_mps=pathget(d, "horizontal_speed", "mean_mps"),
               flown_m=pathget(d, "path", "flown_m"),
               tracking_p90_m=pathget(d, "tracking", "xyz_m", "p90"))
    log=run/"traj.log"
    if log.is_file():
        with log.open(errors="replace") as f:
            minco=0; over=[]
            for line in f:
                minco+=("TrajOpt failed" in line)
                match=re.search(r"Replan over time\(([0-9.]+) s\)",line)
                if match: over.append(float(match.group(1)))
            row["minco_rejections"]=minco
            row["replan_timeout_count"]=len(over)
            row["replan_timeout_mean_s"]=statistics.mean(over) if over else None
    log=run/"fcu_client.log"
    if log.is_file():
        with log.open(errors="replace") as f:
            reasons=[line.strip() for line in f if re.search(r"\babort\b", line, re.IGNORECASE)]
        row["abort_reason"]=reasons[-1][:350] if reasons else ""
    return row

def mean(rows, key):
    v=[r[key] for r in rows if isinstance(r.get(key),(int,float))]
    return f"{statistics.mean(v):.3f}" if v else "—"

def write_reports(out, rows, state, diagnostic_count=4, profile="original"):
    with (out/"results.csv").open("w", newline="") as f:
        w=csv.DictWriter(f, fieldnames=FIELDS, extrasaction="ignore")
        w.writeheader(); w.writerows(rows)
    formal=[r for r in rows if r["kind"]=="formal"]
    lines=["# 第十二阶段真机可视化 SITL 对照实验", "", f"状态：{state}",
           f"CPU 调度：{profile}", f"诊断：{len(rows)-len(formal)}/{diagnostic_count}；正式实验：{len(formal)}/18（已尝试，含失败）",
           "", "原始数据路径在 results.csv；每轮使用原始评分规则，未评分不视为通过。恢复的记录若退出码未知，仅表示评分证据存在，不视为综合验收通过。",
           "接触样本是 DataFlash 原始真值记录，不等于独立碰撞次数。速度/时长仅在完成任务的样本中对照。",
           "", "|地图|速度档|已尝试/计划|评分通过|评分缺失|航点完成率均值 %|通过样本实测水平速度 m/s|通过样本时长 s|最小真值净空 m（所有有效轮次）|通过样本跟踪P90 m|有接触样本的轮数（真值存在）|",
           "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|"]
    for world in WORLDS:
        for speed in (2,4):
            group=[r for r in formal if r["world"]==world and r["speed_mps"]==speed]
            passed=[r for r in group if r["status"]=="pass" and r["exit_code"]==0]
            available=[r for r in group if isinstance(r.get("contact_samples"),int)]
            contacts=sum(r["contact_samples"]>0 for r in available)
            missing=sum(r["status"]=="unscored" for r in group)
            clearance=[r["min_clearance_m"] for r in group if isinstance(r.get("min_clearance_m"),(int,float))]
            min_clearance=f"{min(clearance):.3f}" if clearance else "—"
            lines.append(f"|{world}|{speed}|{len(group)}/3|{len(passed)}|{missing}|{mean(group,'waypoint_pct')}|{mean(passed,'mean_horizontal_mps')}|{mean(passed,'duration_s')}|{min_clearance}|{mean(passed,'tracking_p90_m')}|{contacts}/{len(available)}|")
    lines.extend(["","## 逐轮诊断结果",""])
    for r in rows:
        if r["kind"]=="diagnostic":
            lines.append(f"- {r['world']} {r['speed_mps']} m/s：{r['status']}，航点 {r.get('reached','—')}/{r.get('expected','—')}，MINCO 拒绝次数 {r.get('minco_rejections','—')}，重规划超时 {r.get('replan_timeout_count','—')} 次。")
    lines.extend(["","## 解释","",
                  "- 固定三种发布地图，两个原版速度配置，每工况三次重复；不是随机地图总体性能估计。",
                  "- 失败轮次保留并计入分母。未达到下一航点的短悬停不能当作成功避障。",
                  "- 轨迹失败原因需结合每轮 traj.log、fcu_client.log、score.json 判断。诊断门未通过则暂停正式批量，不把诊断替代正式实验。"])
    (out/"summary.md").write_text("\n".join(lines)+"\n")
    (out/"progress.json").write_text(json.dumps({"state":state,"attempted_formal":len(formal),"profile":profile,"rows":rows},ensure_ascii=False,indent=2))

def prepare_map():
    # Use the project's own environment to create a separate diagnostic world.
    cmd = """from pathlib import Path
import yaml
p=Path('sim/worlds')
d=yaml.safe_load((p/'forest_hex20_dense.yaml').read_text())
d.pop('v2',None)
d['pillars']=[]
d['mission']['shape']='straight'
d['mission']['corners']=[[10.0,0.0,2.0]]
(p/'stage12_diag_open.yaml').write_text(yaml.safe_dump(d,sort_keys=False))
"""
    subprocess.run([str(REPO/".build/native-run"), "python3", "-c", cmd],check=True,cwd=REPO)

def run_case(out, campaign, kind, world, speed, repeat, affinity=None):
    if shutil.disk_usage(REPO).free < 2*1024**3:
        raise RuntimeError("磁盘空间低于 2 GiB，停止以保留已有证据")
    tag=f"{campaign}-{kind[0]}-{Path(world).stem}-{speed}ms-r{repeat}"
    env=dict(os.environ, STAGE12_WORLD=world, STAGE12_SPEED=str(speed),
             STAGE12_TAG=tag, STAGE12_AUTOCLOSE="1")
    if affinity: env.update(affinity)
    print(f"\n===== {kind} | {world} | {speed} m/s | repeat {repeat} =====", flush=True)
    print("RViz 关闭将停止本轮；请保持窗口打开。",flush=True)
    rc=subprocess.call(["bash",str(WORK/"run_stage12_visual.sh")],env=env,
                       cwd=WORK)
    # Keep only the tail of each visualization log, not another copy of flight data.
    for name in ("live","world","route","bridge"):
        log=REPO/".build"/f"rviz-{name}.log"
        if log.is_file():
            with log.open("rb") as f:
                f.seek(max(0,log.stat().st_size-16000))
                (out/f"{tag}-rviz-{name}.log").write_bytes(f.read())
    row=read_result(REPO/".runs"/f"missionA-{tag}-01-01",
              dict(kind=kind,world=world,speed_mps=speed,repeat=repeat,tag=tag,exit_code=rc))
    print(f"结果：{row['status']} {row.get('reached','—')}/{row.get('expected','—')} 航点，退出码 {rc}",flush=True)
    return row

def stop_on_signal(signum, frame):
    # Let main's existing exception/finally path persist an honest stopped state.
    raise KeyboardInterrupt(f"收到 {signal.Signals(signum).name}")

def main():
    signal.signal(signal.SIGTERM, stop_on_signal)
    ap=argparse.ArgumentParser()
    ap.add_argument("--plan",action="store_true",help="only print plan; no simulations")
    ap.add_argument("--native-pcore",action="store_true",help="retry dense diagnostics using this laptop's known P/E topology")
    ap.add_argument("--resume",help="resume an interrupted native-pcore campaign by its exact directory name")
    
    args=ap.parse_args()
    if args.resume and not args.native_pcore: ap.error("--resume requires --native-pcore")
    diagnostics=DIAGNOSTICS[2:] if args.native_pcore else DIAGNOSTICS
    profile="native-pcore" if args.native_pcore else "original"
    affinity=NATIVE_PCORE if args.native_pcore else {}
    if args.plan:
        if affinity: print("CPU affinity:",affinity)
        for w,s in diagnostics: print("diagnostic",w,s)
        for w,s,r in FORMAL: print("formal",w,s,r)
        return 0
    if not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")):
        raise SystemExit("请从 Ubuntu 桌面终端启动；不会后台运行。")
    if affinity:
        if not set(range(20)).issubset(os.sched_getaffinity(0)):
            raise SystemExit("当前 CPU 可用范围不符合已验证的20线程拓扑，停止。")
        p=[int(Path(f"/sys/devices/system/cpu/cpu{i}/cpufreq/cpuinfo_max_freq").read_text()) for i in range(20)]
        if not min(p[:12])>max(p[12:]):
            raise SystemExit("CPU P/E 核拓扑与已核实的配置不一致，停止。")
    campaign=args.resume or "stage12-"+datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    if not re.fullmatch(r"stage12-\d{8}-\d{6}",campaign):
        raise SystemExit("无效的批次名称")
    out=WORK/"stage12_campaigns"/campaign
    profile_record={"profile":profile,"affinity":affinity,"replan_budget_unchanged_s":0.12}
    if args.resume:
        existing=json.loads((out/"cpu_profile.json").read_text())
        if existing != profile_record: raise SystemExit("CPU 配置不一致，禁止混用结果")
        rows=json.loads((out/"progress.json").read_text())["rows"]
        for kind,world,speed,repeat in [("diagnostic",w,s,1) for w,s in diagnostics]+[("formal",w,s,r) for w,s,r in FORMAL]:
            tag=f"{campaign}-{kind[0]}-{Path(world).stem}-{speed}ms-r{repeat}"
            if any(row["tag"]==tag for row in rows): continue
            run=REPO/".runs"/f"missionA-{tag}-01-01"
            if (run/"score.json").is_file():
                row=read_result(run,dict(kind=kind,world=world,speed_mps=speed,repeat=repeat,tag=tag,exit_code=None))
                if row["status"] in ("pass","fail"):
                    rows.append(row)
                    print(f"恢复已有实际评分，不重复跑：{tag} {row['status']} {row.get('reached')}/{row.get('expected')}（原进程退出码未知）",flush=True)
            elif run.exists():
                raise SystemExit(f"存在无评分的旧运行：{run}，需单独核对，不能覆盖。")
    else:
        out.mkdir(parents=True,exist_ok=False)
        rows=[]
        (out/"cpu_profile.json").write_text(json.dumps(profile_record,indent=2))
    def existing_case(kind,world,speed,repeat):
        return next((r for r in rows if r["kind"]==kind and r["world"]==world and r["speed_mps"]==speed and r["repeat"]==repeat),None)
    state="诊断开始"
    def report(message): write_reports(out,rows,message,len(diagnostics),profile)
    report(state)
    try:
        if not args.native_pcore: prepare_map()
        for world,speed in diagnostics:
            row=existing_case("diagnostic",world,speed,1)
            if row is None:
                row=run_case(out,campaign,"diagnostic",world,speed,1,affinity); rows.append(row)
            report("诊断进行中")
            if row["status"]=="unscored" or row["exit_code"]==125:
                raise RuntimeError("诊断没有有效评分或可视化关闭，停止")
            if not args.native_pcore and len(rows)==2 and not any((r.get("reached") or 0)>1 for r in rows):
                raise RuntimeError("两个无障碍控制均未达到下一航点；需要排查公共规划链路，暂停正式实验")
        if not any((r.get("reached") or 0)>1 for r in rows if r["world"] in WORLDS):
            raise RuntimeError("密柱两个速度档均未达到下一航点；需继续排查 MINCO，暂停批量实验")
        for world,speed,repeat in FORMAL:
            row=existing_case("formal",world,speed,repeat)
            if row is None:
                row=run_case(out,campaign,"formal",world,speed,repeat,affinity); rows.append(row)
            report("正式实验进行中")
            if row["status"]=="unscored" or row["exit_code"]==125:
                raise RuntimeError("未评分或可视化关闭，停止，避免后台继续运行")
        state="18 轮正式实验均已尝试，结果详见评分"
        return 0
    except (RuntimeError, subprocess.CalledProcessError, KeyboardInterrupt) as e:
        state=f"停止：{e or '用户中断'}"
        print(state,flush=True)
        return 1
    finally:
        report(state)
        print(f"结果目录：{out}\n对照分析：{out/'summary.md'}",flush=True)

if __name__=="__main__":
    sys.exit(main())
