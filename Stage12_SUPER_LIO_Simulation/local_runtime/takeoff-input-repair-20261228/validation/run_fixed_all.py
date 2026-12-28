"""Fixed final [2,4,4,4] schedule after both repairs; all attempts stay recorded."""
from pathlib import Path
import subprocess
import sys
here=Path(__file__).resolve().parent
root=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
for speed,repeat in [(2,1),(4,1),(4,2),(4,3)]:
    tag=f'takeoff-fixed-20261228-{speed}ms-r{repeat}'
    with (here/f'{tag}.log').open('w') as log:
        result=subprocess.run([sys.executable,str(here/'run_case.py'),'--speed',str(speed),'--tag',tag,
            '--role','ground-and-truth-transport-fixed'],stdout=log,stderr=subprocess.STDOUT)
    print(f'{tag}: runner exit={result.returncode}',flush=True)
    if result.returncode:raise SystemExit(result.returncode)
    run=root/'.runs'/f'missionA-{tag}-01-01'
    command=[str(root/'.build/native-run'),'taskset','-c','18','python3',str(here/'analyze_case.py'),str(run),
             str(here/'runs'/tag/'analysis.json')]
    analysis=subprocess.run(command,capture_output=True,text=True)
    print(analysis.stdout,flush=True)
    if analysis.returncode:
        print(analysis.stderr,flush=True);raise SystemExit(analysis.returncode)
