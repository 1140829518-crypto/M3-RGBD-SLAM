from pathlib import Path
import csv
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import MaxNLocator
O=Path(__file__).resolve().parents[1];I=O/'07_FIGURES/INPUT_CSV'
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'pdf.fonttype':42,'ps.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
fig,axs=plt.subplots(2,3,figsize=(7.05,6.7))
colors={'GT':'black','BBOX':'#1864ab','MASK':'#d62728'}
for j,(seq,title) in enumerate([('3_walking_rpy','walking_rpy'),('3_walking_halfsphere','halfsphere'),('rgbd_bonn_synchronous','Bonn synchronous')]):
 for i,common in enumerate([False,True]):
  ax=axs[i,j]
  for arm in ['BBOX','MASK']:
   p=I/('MVSB_'+seq+'_'+arm+'_R1_'+('common_10RUNS' if common else 'full')+'.csv');r=list(csv.DictReader(p.open()));k=np.array([int(x['input_index']) for x in r]);cols=['x','y'] if common else ['aligned_x','aligned_y'];x=np.array([[float(z[c]) for c in cols] for z in r]);g=np.array([[float(z[c]) for c in ['gt_x','gt_y']] for z in r])
   for name,y in [(arm,x)]+([('GT',g)] if arm=='MASK' else []):
    for n,ind in enumerate(np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)):
     ax.plot(y[ind,0],y[ind,1],color=colors[name],ls='--' if name=='BBOX' else '-',lw=1.6 if name=='MASK' else 1,label=('Ground truth' if name=='GT' else name) if n==0 else None,zorder=5 if name=='GT' else 3)
  ax.set(title=f'({chr(97+3*i+j)}) {title}',xlabel='x (m)',ylabel='y (m)');ax.set_aspect('equal',adjustable='datalim');ax.grid(True,lw=.5,color='#ddd');ax.xaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_locator(MaxNLocator(4));ax.tick_params(labelsize=8)
h,l=axs[0,0].get_legend_handles_labels();d=dict(zip(l,h));fig.legend([d[k] for k in ['Ground truth','BBOX','MASK']],['Ground truth','BBOX','MASK'],loc='lower center',ncol=3,frameon=False)
fig.subplots_adjust(left=.08,right=.99,bottom=.10,top=.95,wspace=.5,hspace=.5)
for ext in ['png','pdf','eps']:fig.savefig(O/'07_FIGURES'/('MASK_BBOX_SIX_PANEL.'+ext),dpi=600,bbox_inches='tight',facecolor='white')
