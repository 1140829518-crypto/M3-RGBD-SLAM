"""Re-render archived, already SE(3)-aligned trajectories; no estimator is run."""
from pathlib import Path
import csv,json,hashlib,shutil,textwrap
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import FancyBboxPatch,Rectangle,FancyArrowPatch
from matplotlib.ticker import MaxNLocator
O=Path(__file__).resolve().parents[1];B=Path(__import__('os').environ['M3_FIGURE_EVIDENCE_ROOT'])
S=B/'07_FINAL_FIGURES/TRAJECTORY_COMPARISONS';F=O/'07_FIGURES';I=F/'INPUT_CSV';I.mkdir(exist_ok=True)
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlesize':9,'axes.labelsize':9,'legend.fontsize':8,'pdf.fonttype':42,'ps.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
def read(p):return list(csv.DictReader(p.open()))
M=read(S/'TRAJECTORY_RUN_MANIFEST.csv')
C={'GT':'black','M3':'#d62728','M0':'#808080','ORB_SLAM2':'#1864ab','ORB_SLAM3':'#7b2cbf','DynaSLAM_G':'#e58a00','DynaSLAM_NG':'#208b3a','DynaPix':'#00a4b4','BBOX':'#1864ab','MASK':'#d62728'}
LS={'GT':'-','M3':'-','M0':'--','ORB_SLAM2':'--','ORB_SLAM3':'-.','DynaSLAM_G':'--','DynaSLAM_NG':'-','DynaPix':'-.','BBOX':'--','MASK':'-'}
LAB={'GT':'Ground truth','M3':'M3 (Ours)','ORB_SLAM2':'ORB-SLAM2','ORB_SLAM3':'ORB-SLAM3†','DynaSLAM_G':'DynaSLAM-G','DynaSLAM_NG':'DynaSLAM-NG','DynaPix':'DynaPix‡'}
seq=['1_desk','1_rpy','3_walking_xyz','3_walking_rpy','3_walking_halfsphere','rgbd_bonn_person_tracking','rgbd_bonn_synchronous']
names=['fr1_desk','fr1_rpy','walking_xyz','walking_rpy','walking_halfsphere','Bonn person_tracking','Bonn synchronous'];N=dict(zip(seq,names))
provenance=[]
def use(p):
 q=I/p.name
 if not q.exists():shutil.copyfile(p,q)
 provenance.append({'source':str(p),'copy':str(q.relative_to(O)),'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
 return read(p)
def arr(r,cols):return np.array([[float(v[c]) for c in cols] for v in r])
def data(row,common=False):
 suffix='_common_ALL_R1.csv' if common else '_full.csv'
 r=use(S/'INPUT_CSV'/(row['run_id']+suffix));k=arr(r,['input_index']).ravel().astype(int)
 x=arr(r,['x','y','z'] if common else ['aligned_x','aligned_y','aligned_z'])
 return k,x,arr(r,['gt_x','gt_y','gt_z']),arr(r,['timestamp']).ravel()
def entries(s):return [r for r in M if r['sequence']==s and r['representative']=='True' and r['method'] not in ('MASK','BBOX')]
def line(ax,k,x,method,dim=(0,1),label=True):
 for j,ind in enumerate(np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)):
  if not len(ind):continue
  ax.plot(*[x[ind,d] for d in dim],color=C[method],ls=LS[method],lw=1.7 if method in ('M3','MASK') else 1.0,label=LAB.get(method,method) if j==0 and label else None,zorder=6 if method=='GT' else 4)
def axes(ax,title):
 ax.set(xlabel='x (m)',ylabel='y (m)',title=title);ax.set_aspect('equal',adjustable='datalim');ax.grid(True,color='#dddddd',lw=.5);ax.xaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_locator(MaxNLocator(4));ax.tick_params(labelsize=8,pad=2)
def legend(fig,axs):
 h={}
 for a in axs:
  hh,ll=a.get_legend_handles_labels();h.update(zip(ll,hh))
 fig.legend(h.values(),h.keys(),loc='lower center',ncol=min(4,len(h)),frameon=False,bbox_to_anchor=(.5,.005))
def save(fig,stem):
 for ext in ('pdf','eps','png'):fig.savefig(F/(stem+'.'+ext),dpi=600,bbox_inches='tight',facecolor='white')
 plt.close(fig)
zoom=[]
for tag,ss in [('A',seq[:2]),('B',seq[2:5]),('C',seq[5:])]:
 dynamic=tag!='A';fig,axs=plt.subplots(2 if dynamic else 1,len(ss),figsize=(7.05,5.35 if dynamic else 3.45),squeeze=False)
 for j,s in enumerate(ss):
  rr=use(S/'INPUT_CSV'/('GROUND_TRUTH_'+s+'.csv'));kg=arr(rr,['input_index']).ravel().astype(int);g=arr(rr,['gt_x','gt_y','gt_z']);t=arr(rr,['timestamp']).ravel()
  ax=axs[0,j];line(ax,kg,g,'GT')
  for r in entries(s):k,x,_,_=data(r);line(ax,k,x,r['method'])
  axes(ax,'('+chr(97+j)+') '+N[s])
  if dynamic:
   # Identical rule fixed before inspecting method errors: central 40–60% GT time.
   low=t[0]+.4*(t[-1]-t[0]);high=t[0]+.6*(t[-1]-t[0]);z=g[(t>=low)&(t<=high),:2]
   lo=z.min(0);hi=z.max(0);mid=(lo+hi)/2;size=max(float((hi-lo).max())*1.2,.20);lo=mid-size/2;hi=mid+size/2
   ax.add_patch(Rectangle(lo,size,size,fill=False,ec='#222222',lw=1,ls=':',zorder=20))
   a=axs[1,j];line(a,kg,g,'GT')
   for r in entries(s):k,x,_,_=data(r);line(a,k,x,r['method'])
   axes(a,'('+chr(97+len(ss)+j)+') Detail');a.set_aspect('equal',adjustable='box');a.set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]))
   zoom.append(dict(sequence=s,selection='GT temporal 40–60%; square XY bounds +20%, minimum 0.20 m; all method trajectories retained in full panel',time_start=float(low),time_end=float(high),xmin=lo[0],xmax=hi[0],ymin=lo[1],ymax=hi[1]))
 legend(fig,axs.ravel());fig.subplots_adjust(left=.08,right=.985,bottom=.17 if dynamic else .24,top=.92,wspace=.48,hspace=.65);save(fig,'TRAJECTORY_'+tag+'_FULL_ZOOM')
 # Common-support figure uses unchanged archived, re-aligned CSVs.
 fig,axs=plt.subplots(1,len(ss),figsize=(7.05,3.45),squeeze=False)
 for j,s in enumerate(ss):
  ax=axs[0,j]
  for idx,r in enumerate(entries(s)):
   k,x,g,t=data(r,True)
   if idx==0:line(ax,k,g,'GT')
   line(ax,k,x,r['method'])
  axes(ax,'('+chr(97+j)+') '+N[s])
 legend(fig,axs.ravel());fig.subplots_adjust(left=.08,right=.985,bottom=.24,top=.92,wspace=.48);save(fig,'TRAJECTORY_'+tag+'_COMMON')

# Corrected former Fig. 6: a single four-panel figure with unique labels and separated 3D axes.
es=[r for r in entries(seq[4]) if r['method'] in ('M3','DynaPix')]
fig=plt.figure(figsize=(7.05,6.5));gs=fig.add_gridspec(2,2,wspace=.45,hspace=.46,left=.09,right=.96,bottom=.12,top=.95)
ax1=fig.add_subplot(gs[0,0]);ax2=fig.add_subplot(gs[0,1]);ax3=fig.add_subplot(gs[1,0],projection='3d');ax4=fig.add_subplot(gs[1,1]);xx=[]
common=set.intersection(*[set(data(r)[0]) for r in es])
for j,r in enumerate(es):
 k,x,g,t=data(r);method=r['method'];line(ax1,k,x,method);line(ax3,k,x,method,(0,1,2));xx.extend([x,g])
 # Full-support fitted estimates are already stored; common pair is all inputs here.
 assert set(k)==common, 'DynaPix pair common support requires an explicit new SE3 refit'
 line(ax2,k,x,method)
 if j==0:
  line(ax1,k,g,'GT');line(ax2,k,g,'GT');line(ax3,k,g,'GT',(0,1,2))
 for z,ind in enumerate(np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)):
  ax4.plot(t[ind]-t[0],np.linalg.norm(x[ind]-g[ind],axis=1),color=C[method],ls=LS[method],lw=1.4,label=LAB.get(method,method) if z==0 else None)
axes(ax1,'(a) Full valid support');axes(ax2,'(b) Common valid support')
a=np.vstack(xx);mid=(a.max(0)+a.min(0))/2;rad=np.ptp(a,axis=0).max()/2
ax3.set(xlim=(mid[0]-rad,mid[0]+rad),ylim=(mid[1]-rad,mid[1]+rad),zlim=(mid[2]-rad,mid[2]+rad));ax3.set_box_aspect((1,1,1));ax3.view_init(23,-57)
ax3.set_title('(c) Equal-scale 3D',pad=10);ax3.set_xlabel('x (m)',labelpad=5);ax3.set_ylabel('y (m)',labelpad=5);ax3.set_zlabel('z (m)',labelpad=4)
for axis in [ax3.xaxis,ax3.yaxis,ax3.zaxis]:axis.set_major_locator(MaxNLocator(3))
ax3.tick_params(labelsize=7,pad=0);ax4.set(xlabel='Elapsed input time (s)',ylabel='Translation error (m)',title='(d) Full-support absolute error');ax4.grid(True,color='#dddddd',lw=.5);legend(fig,[ax1]);save(fig,'DYNAPIX_M3_FOUR_PANEL')

# Readable, vector system and branch diagrams. These depict existing code only.
def box(ax,xy,w,h,text,color='#edf3fa',fs=8.5):
 text='\n'.join(textwrap.fill(line,width=max(13,int(w*88)),break_long_words=False) for line in text.split('\n'))
 ax.add_patch(FancyBboxPatch(xy,w,h,boxstyle='round,pad=.012',fc=color,ec='#3c5265',lw=.9));ax.text(xy[0]+w/2,xy[1]+h/2,text,ha='center',va='center',fontsize=fs)
def arrow(ax,a,b,label=None):
 ax.add_patch(FancyArrowPatch(a,b,arrowstyle='-|>',mutation_scale=10,color='#3c5265',lw=1))
 if label:ax.text((a[0]+b[0])/2,(a[1]+b[1])/2+.025,label,ha='center',fontsize=8)
fig,ax=plt.subplots(figsize=(7.05,3.4));ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
box(ax,(.02,.70),.18,.20,'Current RGB-D\nframe')
box(ax,(.27,.70),.27,.20,'YOLOv5s-seg\ncurrent person masks')
box(ax,(.63,.70),.34,.20,'Union mask + detection fields\nframe / timestamp identity')
arrow(ax,(.20,.80),(.27,.80));arrow(ax,(.54,.80),(.63,.80))
box(ax,(.02,.35),.25,.20,'Native ORB extraction\nand matching')
box(ax,(.37,.35),.25,.20,'Pixel association filter\n+ 30 / 6 / 15 safeguard','#fce9e8')
box(ax,(.72,.35),.25,.20,'Native pose optimizer\nrobust geometry')
arrow(ax,(.27,.45),(.37,.45));arrow(ax,(.62,.45),(.72,.45));arrow(ax,(.80,.70),(.50,.55),'mask lookup');arrow(ax,(.405,.70),(.145,.55),'then tracking')
box(ax,(.28,.03),.43,.16,'Inherited mapping, loop closure\nand relocalization','#f1f1f1');arrow(ax,(.845,.35),(.71,.11))
ax.text(.02,.235,'Same-frame semantic inference precedes tracking.',fontsize=8)
save(fig,'METHOD_SYSTEM')
fig,ax=plt.subplots(figsize=(7.05,3.55));ax.set(xlim=(0,1),ylim=(0,1));ax.axis('off')
box(ax,(.02,.72),.25,.20,'Non-null slots A\nfeature + map point')
box(ax,(.38,.72),.26,.20,'Mask-hit slots R\nRetained Q = A \\ R','#fce9e8');arrow(ax,(.27,.82),(.38,.82))
box(ax,(.38,.39),.26,.20,'N(Q) ≥ 30 slots\nC(Q) ≥ 6 cells\nZ(Q) ≥ 15 depths','#fff3d6');arrow(ax,(.51,.72),(.51,.59))
box(ax,(.02,.08),.27,.21,'Fail: preserve A\nNo semantic deletion','#edf3fa');box(ax,(.71,.39),.27,.20,'Pass: clear slots in R\nreset their outlier flags','#e8f4eb')
arrow(ax,(.38,.49),(.155,.29),'any check fails');arrow(ax,(.64,.49),(.71,.49));ax.text(.675,.535,'pass',ha='center',fontsize=7)
box(ax,(.40,.08),.27,.21,'Native pose optimizer\non resulting slots','#f1f1f1');arrow(ax,(.29,.18),(.40,.18));arrow(ax,(.845,.39),(.67,.18))
ax.text(.025,.005,'The native optimizer determines the final geometric inliers.',fontsize=8)
save(fig,'METHOD_ASSOCIATION_GUARD')

# Preserve remaining plots, source data and all-repeat atlases without regeneration of SLAM.
for name in ['FIG2_SEMANTIC_OUTPUT','PUBLIC_MEANS_SD','PUBLIC_RPE_MEANS_SD','ONLINE_RUNTIME_MEANS_P95']:
 for ext in ('png','pdf','eps'):
  p=B/'07_FINAL_FIGURES'/(name+'.'+ext)
  if p.exists():shutil.copyfile(p,F/p.name)
for name in ['FIG_E_FULL_R1','FIG_E_COMMON_R1','FIG_E_TRACKING_R1']:
 for ext in ('png','pdf','eps'):shutil.copyfile(S/(name+'.'+ext),F/(name+'.'+ext))
for name in ['SUPPLEMENT_ALL_QUALIFIED_REPEATS.pdf','SUPPLEMENT_ABLATION_ALL_REPEATS.pdf','TRAJECTORY_RUN_MANIFEST.csv','FROZEN_METRIC_RECONSTRUCTION_CHECK.csv','TRAJECTORY_FIGURE_PROVENANCE.md']:
 shutil.copyfile(S/name,F/name)
with (F/'ZOOM_SELECTION.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=list(zoom[0]));w.writeheader();w.writerows(zoom)
with (F/'FIGURE_INPUT_PROVENANCE.csv').open('w',newline='') as f:
 w=csv.DictWriter(f,fieldnames=['source','copy','sha256']);w.writeheader();w.writerows({r['source']:r for r in provenance}.values())
print('Written publication figures; archived input files:',len({r['source'] for r in provenance}))
