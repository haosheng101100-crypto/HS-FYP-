"""Compare only the static-map publishing mode with RViz visible in both arms."""
import datetime
import json
import os
from pathlib import Path
import signal
import subprocess
import time

HERE=Path(__file__).resolve().parents[1]
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
hz=os.sysconf('SC_CLK_TCK')


def pids():
    found={}
    for item in Path('/proc').iterdir():
        if not item.name.isdigit():continue
        try:
            args=(item/'cmdline').read_bytes().decode().split('\0')
            if any(a.endswith('/world_markers.py') for a in args):found['world']=int(item.name)
            if any(a.endswith('/rviz2') for a in args):found['rviz']=int(item.name)
        except (OSError,UnicodeError):pass
    return found


def ticks(pid):
    data=Path(f'/proc/{pid}/stat').read_text().split(') ',1)[1].split()
    return int(data[11])+int(data[12])


results=[]
kind=os.environ.get('STAGE12_DISPLAY_BENCH','world')
cases={'world':[('0','30','0'),('1','30','0')],
       'fps':[('1','30','0'),('1','10','0')],
       'batch':[('1','30','0'),('1','30','1')]}[kind]
for mode,fps,batch in cases:
    tag='staticworld-ab-'+mode+'-'+fps+'fps-batch'+batch+'-'+datetime.datetime.now().strftime('%Y%m%d-%H%M%S')
    env=dict(os.environ,STAGE12_TAG=tag,STAGE12_WORLD='forest_rect14x10_dense.yaml',
             STAGE12_SPEED='2',
             STAGE12_RVIZ_FPS=fps,
             STAGE12_BATCH_WORLD_PRISMS=batch,
             STAGE12_STATIC_WORLD_ONCE=mode,STAGE12_POWER_PROFILE='performance')
    with (HERE/'work'/f'{tag}.log').open('w') as log:
        child=subprocess.Popen(['bash',str(WORK/'run_stage12_current.sh'),'view'],env=env,
                               stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            deadline=time.monotonic()+30
            event=WORK/'stage12_events'/f'{tag}.jsonl'
            while time.monotonic()<deadline:
                if child.poll() is not None:raise RuntimeError('visual scene failed')
                if event.exists() and 'rviz_ready' in event.read_text():break
                time.sleep(.2)
            else:raise TimeoutError('RViz did not become ready')
            processes=pids()
            if set(processes)!={'world','rviz'}:raise RuntimeError(processes)
            deadline=time.monotonic()+10
            while time.monotonic()<deadline:
                view=subprocess.check_output(['xwininfo','-root','-tree'],text=True)
                if any('rviz' in line.lower() and 'x' in line for line in view.splitlines()):break
                time.sleep(.2)
            else:raise RuntimeError('no visible RViz window')
            time.sleep(2)
            samples=[]
            for _ in range(3):
                before={k:ticks(v) for k,v in processes.items()};start=time.monotonic()
                time.sleep(5)
                elapsed=time.monotonic()-start
                samples.append({k:100*(ticks(v)-before[k])/hz/elapsed for k,v in processes.items()})
            result=dict(tag=tag,static_world_once=mode,rviz_fps=int(fps),batch_prisms=batch,rviz_window_present=True,
                        samples_cpu_percent_of_one_logical_cpu=samples,
                        mean_cpu_percent={k:sum(s[k] for s in samples)/len(samples) for k in processes})
            results.append(result)
            print(json.dumps(result),flush=True)
        finally:
            os.killpg(child.pid,signal.SIGTERM)
            try:child.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait()
    time.sleep(2)
names={'world':'静态地图重复发布对照20261225.json','fps':'RViz渲染帧率对照20261225.json','batch':'RViz批量几何绘制对照20261225.json'}
variables={'world':'static world republish vs retained map','fps':'RViz frame rate 30 vs 10','batch':'individual prism markers vs geometrically identical triangle mesh'}
target=HERE/'outputs'/names[kind]
target.write_text(json.dumps(dict(no_flight=True,only_variable=variables[kind],runs=results),ensure_ascii=False,indent=2)+'\n')
