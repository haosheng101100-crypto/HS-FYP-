"""Compare recorded scan latency with retained firmware warnings; no causal claim."""
import csv
import datetime
import json
from pathlib import Path
import statistics
import subprocess

HERE=Path(__file__).resolve().parents[1]
rows=list(csv.DictReader((HERE/'outputs/最终批次全部尝试.csv').open()))
old=json.loads((HERE/'outputs/可视化部署诊断复验.json').read_text())
rows.append(dict(tag=old['tag'],run_path=old['run_path']))
journal=subprocess.run(['journalctl','--since','2026-12-24 12:00:00','--until','2026-12-25 00:00:00',
    '--grep','ACPI BIOS Error','--no-pager','-o','json'],capture_output=True,text=True,check=True)
events=[]
for line in journal.stdout.splitlines():
    try:
        e=json.loads(line)
        events.append(dict(epoch_s=int(e['__REALTIME_TIMESTAMP'])/1e6,message=e['MESSAGE']))
    except (ValueError,KeyError):pass
output=[]
for row in rows:
    run=Path(row['run_path'])
    wire=list(csv.DictReader((run/'wire.csv').open()))
    offsets=[float(w['cmd_source_us'])/1e6-float(w['cmd_rx_mono_us'])/1e6 for w in wire if float(w['cmd_source_us'])>1e15]
    if not offsets:continue
    offset=statistics.median(offsets)
    phases=list(csv.DictReader((run/'phase.csv').open()))
    phases=[p for p in phases if float(p['t_sim_us'])>0]
    scans=list(csv.DictReader((run/'scans.csv').open()))
    valid=[s for s in scans if s['reason']=='ok']
    def epoch(scan):
        t=float(scan['t_start_us'])/1e6
        phase=min(phases,key=lambda p:abs(float(p['t_sim_us'])/1e6-t))
        return float(phase['t_wall'])+offset+t-float(phase['t_sim_us'])/1e6
    first,last=min(epoch(s) for s in valid),max(epoch(s) for s in valid)
    nearby=[e for e in events if first-2<=e['epoch_s']<=last+2]
    slow=[]
    for s in valid:
        if float(s['cast_ms'])<=100:continue
        t=epoch(s)
        nearest=min(events,key=lambda e:abs(e['epoch_s']-t)) if events else None
        slow.append(dict(scan=s,estimated_start_epoch_s=t,
                         nearest_acpi_warning_delta_s=None if nearest is None else nearest['epoch_s']-t))
    output.append(dict(tag=row['tag'],estimated_epoch_window=[first,last],
        scan_max_ms=max(float(s['cast_ms']) for s in valid),acpi_warnings_during_run=nearby,slow_scans=slow))
data=dict(time_alignment='source epoch minus bridge receive monotonic, local phase sim/wall mapping; millisecond-scale recording lag remains',
          caution='Temporal proximity is not proof of causation; original run lacks CPU frequency/thermal/memory trace.',
          journal_events=events,runs=output)
(HERE/'outputs/历史雷达异常与系统事件对照20261225.json').write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
print(json.dumps(dict(journal_acpi_events=len(events),runs=len(output),
    runs_with_acpi=[dict(tag=r['tag'],max_ms=r['scan_max_ms'],events=len(r['acpi_warnings_during_run']),slow_frames=len(r['slow_scans'])) for r in output if r['acpi_warnings_during_run']],
    slow_runs=[dict(tag=r['tag'],frames=len(r['slow_scans']),nearest_warning_deltas_s=[s['nearest_acpi_warning_delta_s'] for s in r['slow_scans']]) for r in output if r['slow_scans']]),ensure_ascii=False,indent=2))
