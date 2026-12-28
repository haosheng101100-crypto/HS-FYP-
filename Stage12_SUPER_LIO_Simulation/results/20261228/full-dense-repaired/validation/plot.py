"""Static complete-map overview; long corridors have dedicated wide panels."""
import json,sys
from pathlib import Path
from types import SimpleNamespace
import numpy as np
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm');sys.path.insert(0,str(ROOT/'scripts'))
from plot_sitl import plt,apply_font,draw_map
from score_sitl import World
from matplotlib.lines import Line2D
BASE=Path(__file__).resolve().parent;OUT=BASE.parents[1]/'outputs/full-dense-20261228'
NAMES=['密柱六边形','密柱矩形','100米密柱直道'];COLORS=['#007f6e','#1768a5','#b46222']


def main():
 data=json.loads((OUT/'原完整工况修复版18轮核验20261228.json').read_text());apply_font();plt.rcParams.update({'svg.fonttype':'none','font.size':9})
 fig=plt.figure(figsize=(13,12));grid=fig.add_gridspec(4,2,height_ratios=[3.2,2.6,1.2,1.2],left=.07,right=.96,top=.86,bottom=.065,hspace=.7,wspace=.26)
 t=data['totals'];fig.suptitle('原完整地图复测：18轮真实结果均保留',x=.07,ha='left',fontsize=18)
 fig.text(.07,.93,f"当前修复版0.45米规划包络；原评分机体0.225米。任务通过{t['task_pass']}/18；完整评分使用原始数据。",fontsize=10,color='#526274')
 fig.legend(handles=[Line2D([0],[0],color=c,lw=2,label=f'第{i}次重复') for i,c in enumerate(COLORS,1)],loc='upper right',bbox_to_anchor=(.965,.917),ncol=3,frameon=False,fontsize=9)
 fig.text(.07,.895,'虚线为名义航点连线；彩色为5Hz降采样真值。起飞后早退的轨迹集中在起点，不能当作完成全航线。',fontsize=9,color='#526274')
 for si,speed in enumerate([2,4]):
  for wi,world in enumerate(data['config']['worlds']):
   ax=fig.add_subplot(grid[wi,si] if wi<2 else grid[2+si,:])
   group=[r for r in data['rows'] if r['world']==world and r['speed']==speed]
   score=json.loads((Path(group[0]['run_path'])/'score.json').read_text());target=np.array(score['waypoints']['targets_xyz_m'])
   d=SimpleNamespace(world=World.load(str(ROOT/'sim/worlds'/world)),code='straight' if wi==2 else 'forest',target=target,p=np.empty((0,3)),cw=np.zeros(0,dtype=bool),wire=np.empty((0,9)))
   xy=draw_map(ax,d)
   for row,color in zip(group,COLORS):
    a=json.loads(Path(row['analysis_path']).read_text());points=np.array(a['plot']['truth_xyz_m'],dtype=float)
    ax.plot(*xy(points[:,:2]).T,color=color,lw=1.5,zorder=9)
    if len(points):ax.scatter(*xy(points[-1,:2]),color=color,s=18,marker='x',zorder=10)
   hits=' / '.join(f"{r['reached']}∕{r['expected']}" for r in group)
   ax.set_title(f"{NAMES[wi]} · {speed}米/秒 · {sum(r['status']=='pass' for r in group)}/3通过（航点：{hits}）",loc='left',fontsize=10,pad=12)
   ax.spines[['top','right']].set_visible(False)
 fig.savefig(OUT/'full_dense_overview.svg');fig.savefig(OUT/'full_dense_overview.png',dpi=130);plt.close(fig)


if __name__=='__main__':main()
