"""Run the approved fixed 18-case matrix using the current visible deployment."""
import csv,datetime,fcntl,hashlib,json,os,signal,subprocess,sys,shutil
from pathlib import Path
sys.dont_write_bytecode=True
WORK=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work')
sys.path.insert(0,str(WORK));import stage12_campaign as c

def main():
 signal.signal(signal.SIGTERM,c.stop_on_signal)
 guard=(WORK/'.final18.lock').open('a');fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
 stamp=datetime.datetime.now().strftime('%Y%m%d-%H%M%S');campaign='final18-'+stamp
 out=WORK/'stage12_campaigns'/campaign;out.mkdir(exist_ok=False)
 rows=[];state='正式实验开始'
 config=dict(profile='split-pcore-performance-viz10',planner_cores='2,10',power_profile='performance',viz_publish_hz=10,planned=18,upstream='16d40cb63d73c996e641eca7b4d34a5b08f79c8b',replan_limit_s=.12)
 (out/'campaign_config.json').write_text(json.dumps(config,indent=2))
 def report():c.write_reports(out,rows,state,0,config['profile'])
 report();print(out,flush=True)
 try:
  for i,(world,speed,repeat) in enumerate(c.FORMAL,1):
   if shutil.disk_usage(c.REPO).free<2*1024**3:raise RuntimeError('可用空间低于2GiB，停止')
   tag=f'{campaign}-f-{Path(world).stem}-{speed}ms-r{repeat}'
   print(f'正式 {i}/18: {world} {speed}m/s 第{repeat}次',flush=True)
   env=dict(os.environ,STAGE12_WORLD=world,STAGE12_SPEED=str(speed),STAGE12_TAG=tag,STAGE12_AUTOCLOSE='1')
   with (out/f'{tag}-launcher.log').open('w') as log:
    rc=subprocess.call(['bash',str(WORK/'run_stage12_current.sh')],env=env,stdout=log,stderr=subprocess.STDOUT)
   run=c.REPO/'.runs'/f'missionA-{tag}-01-01'
   row=c.read_result(run,dict(kind='formal',world=world,speed_mps=speed,repeat=repeat,tag=tag,exit_code=rc))
   rows.append(row)
   state=f'正式实验 {i}/18 已记录';report()
   print(json.dumps(row,ensure_ascii=False),flush=True)
   if rc not in (0,2) or row['status']=='unscored' or not row.get('landed'):
    raise RuntimeError(f'第{i}轮退出/数据异常，保留记录，禁止盲目继续：exit={rc},status={row["status"]}')
   events=WORK/'stage12_events'/f'{tag}.jsonl'
   data=[json.loads(s) for s in events.read_text().splitlines()]
   if not any(e['event']=='rviz_ready' for e in data):raise RuntimeError('缺少可视化就绪证据')
  state='18轮正式实验均已完成并评分（包含失败）';report();return 0
 except (Exception,KeyboardInterrupt) as e:
  state=f'停止：{e or "用户中断"}';report();print(state,flush=True);return 1
 finally:print(f'结果目录：{out}',flush=True)

if __name__=='__main__':raise SystemExit(main())
