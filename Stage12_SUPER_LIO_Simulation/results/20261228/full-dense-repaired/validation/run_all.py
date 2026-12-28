"""Speed-first fixed18 schedule; resume skips only fully recorded cases, not failures."""
import json,subprocess,sys
from pathlib import Path
BASE=Path(__file__).resolve().parent

def main():
 config=json.loads((BASE/'campaign_config.json').read_text());rows=[]
 def save(state):
  temp=BASE/'progress.tmp';temp.write_text(json.dumps(dict(state=state,config=config,rows=rows),ensure_ascii=False,indent=2)+'\n');temp.replace(BASE/'progress.json')
 for spec in config['planned']:
  path=BASE/'runs'/spec['tag']/'result.json'
  if path.exists():
   row=json.loads(path.read_text());rows.append(row)
   if row['state']!='completed':save('stopped retained attempt');return 1
   save('resumed recorded '+spec['tag']);continue
  save('running '+spec['tag']);print(f"START {spec['index']}/18 {spec['world']} {spec['speed']}m/s r{spec['repeat']}",flush=True)
  with (BASE/(spec['tag']+'.log')).open('w') as log:
   result=subprocess.run([sys.executable,str(BASE/'run_one.py'),str(spec['index'])],stdout=log,stderr=subprocess.STDOUT)
  row=json.loads(path.read_text()) if path.exists() else dict(spec,state='unrecorded error')
  rows.append(row);save('recorded '+spec['tag']);print(f"RESULT {spec['index']}/18 {row.get('status')} {row.get('reached')}/{row.get('expected')} contacts={row.get('contact_samples')} host={row.get('host_valid')} imu={row.get('imu_continuity_ok')} truth={row.get('truth_chain_ok')}",flush=True)
  if result.returncode:save('stopped '+row.get('error','runner failed'));return result.returncode
 save('all18 completed');return 0

if __name__=='__main__':raise SystemExit(main())
