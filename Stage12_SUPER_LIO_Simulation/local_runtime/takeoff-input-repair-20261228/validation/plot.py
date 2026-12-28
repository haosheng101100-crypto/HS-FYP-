"""Static scientific comparison, with historical failure kept visible."""
import json,sys
from pathlib import Path
import numpy as np
ROOT=Path('/home/sheng-hao/Documents/Codex/2026-12-22/new-chat/work/stage12-data/super_super_apm')
sys.path.insert(0,str(ROOT/'scripts'))
from plot_sitl import plt,apply_font
HERE=Path(__file__).resolve().parents[2];OUT=HERE/'outputs/takeoff-input-20261228'
apply_font();plt.rcParams.update({'svg.fonttype':'none','font.size':10})
data=json.loads((OUT/'起飞高度与输入空档修复核验20261228.json').read_text())
old=json.loads((OUT/'historical_failed_4ms_analysis.json').read_text())
fig,axes=plt.subplots(1,2,figsize=(12,4.5));fig.subplots_adjust(left=.075,right=.97,bottom=.17,top=.79,wspace=.3)
fig.suptitle('起飞高度修复：保留历史失败，对照最终四轮',fontsize=16,x=.075,ha='left')
fig.text(.075,.87,'原评分、原噪声与冻结坐标变换保持；图中真值仅用于离线核验',fontsize=10,color='#526274')
colors=['#007f6e','#1768a5','#b46222','#7c55a3']
for ax in axes:
 ax.spines[['top','right']].set_visible(False);ax.grid(alpha=.2);ax.axhline(0,color='#526274',lw=.8)
 ax.set_xlabel('任务开始后的时间（秒）');ax.set_ylabel('LIO高度 − 真值高度（米）')
p=old['plot_samples'];xy=np.array(p['truth_xyz_m']);lio=np.array(p['lio_xyz_m']);times=np.array(p['time_s']);error=lio[:,2]-xy[:,2]
axes[0].plot(times,error,color='#b73e49',lw=1.7,label='历史4米/秒失败：1/5航点')
axes[0].set_title('历史失败原样保留',loc='left');axes[0].legend(loc='lower left',frameon=False)
for row,color in zip(data['rows'][4:],colors):
 a=json.loads(Path(row['analysis']).read_text());p=a['plot_samples'];xyz=np.array(p['truth_xyz_m']);lio=np.array(p['lio_xyz_m'])
 axes[1].plot(p['time_s'],lio[:,2]-xyz[:,2],color=color,lw=1.3,label=f"{row['speed_mps']}米/秒 轮{row['tag'].split('-r')[-1]}：{row['status']}")
axes[1].set_title('最终双修版本（纵轴单独放大）',loc='left');axes[1].legend(loc='upper right',frameon=False,fontsize=8)
axes[1].set_ylim(-.01,max(.05,data['final']['max_height_error_m']*1.35))
for ax in axes:ax.set_xlim(0,max(30,ax.get_xlim()[1]))
fig.savefig(OUT/'takeoff_height_comparison.svg');fig.savefig(OUT/'takeoff_height_comparison.png',dpi=130)
plt.close(fig)
