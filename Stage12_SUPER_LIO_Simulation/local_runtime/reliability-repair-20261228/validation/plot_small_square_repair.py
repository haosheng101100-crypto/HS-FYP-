"""Compact offline truth-only overview; never used by the online planner."""
import csv
import json
import math
from pathlib import Path
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon
import numpy as np

HERE=Path(__file__).resolve().parents[1]
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from score_sitl import World
from plot_sitl import rectangles

out=HERE/'outputs/reliability-20261228'
data=json.loads((out/'小方阵修复复测核验20261228.json').read_text())
world=World.load(str(ROOT/'sim/worlds/small_square18.yaml'))
fig,axes=plt.subplots(2,2,figsize=(11,8),layout='constrained')
for j,speed in enumerate([2,4]):
    xy,zz=axes[0,j],axes[1,j]
    for x,y,hx,hy,yaw,low,high in rectangles(world):
        if low<=2.<high:
            q=np.array([[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]])
            c,s=math.cos(yaw),math.sin(yaw);q=q@np.array([[c,s],[-s,c]])+[x,y]
            xy.add_patch(Polygon(q,facecolor='#d1d5db',edgecolor='#6b7280',lw=.6))
    target=np.array([[0,0],[6,0],[6,6],[0,6],[0,0]])
    xy.plot(target[:,0],target[:,1],'--',color='#777',lw=1,label='waypoints')
    xy.scatter(target[:,0],target[:,1],s=18,color='#111')
    for row in [r for r in data['rows'] if r['speed_mps']==speed]:
        run=Path(row['run_path'])
        phases=list(csv.DictReader((run/'phase.csv').open()))
        start=float(next(r['t_sim_us'] for r in phases if r['phase']=='takeoff'))/1e6
        stop=float(next(r['t_sim_us'] for r in phases if r['phase']=='land'))/1e6
        points=[]
        with (run/'tap.csv').open() as stream:
            for index,r in enumerate(csv.DictReader(stream)):
                t=float(r['t_sim_us'])/1e6
                if start<=t<=stop and index%12==0:points.append([t-start,float(r['pe']),float(r['pn']),-float(r['pd'])])
        p=np.array(points)
        color=('#b91c1c' if row['status']=='fail' else ['#0369a1','#0f766e','#6d28d9'][row['repeat']-1])
        label=f"r{row['repeat']} {row['status'].upper()}"
        xy.plot(p[:,1],p[:,2],lw=1.5,color=color,label=label)
        zz.plot(p[:,0],p[:,3],lw=1.4,color=color,label=label)
    xy.set(xlim=(-2.8,8.8),ylim=(-2.8,8.8),xlabel='World E (m)',ylabel='World N (m)',title=f'{speed} m/s profile: true horizontal paths')
    xy.set_aspect('equal');xy.grid(alpha=.2);xy.legend(fontsize=8)
    zz.axhline(2.,ls='--',color='#777',lw=1,label='target altitude 2 m')
    zz.set(xlabel='Seconds since takeoff command',ylabel='True altitude (m)',title=f'{speed} m/s profile: altitude (failure remains visible)')
    zz.grid(alpha=.2);zz.legend(fontsize=8)
fig.suptitle('Small-square repair validation: all six attempts, original scoring\n2 m/s: 3/3 PASS | 4 m/s: 2/3 PASS | zero contact in all six',fontsize=13)
fig.savefig(out/'small_square_overview.svg')
fig.savefig(out/'small_square_overview.png',dpi=120)
print(out/'small_square_overview.svg')
