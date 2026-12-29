from pathlib import Path
import os,csv,json
O=Path(__file__).resolve().parents[1];os.environ['MPLCONFIGDIR']=str(O/'ANALYSIS/mplcache')
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import cv2
import metrics_readonly as m
R=list(csv.DictReader((O/'07_FULL_SEQUENCE_RAW_RESULTS.csv').open()));S=list(csv.DictReader((O/'ANALYSIS/RUN_SUMMARY.csv').open()));F=O/'24_FINAL_PAPER_EXPERIMENT_FIGURES';F.mkdir(exist_ok=True)
seqs=['1_desk','1_rpy','3_walking_xyz','3_walking_rpy','3_walking_halfsphere'];arms=['M0','M1','M2','M3'];colors=['#555555','#e69f00','#009e73','#0072b2']
def get(seq,arm,key):return np.array([float(r[key])for r in R if r['sequence']==seq and r['arm']==arm and r.get(key)not in ['',None]])
def save(fig,name):fig.tight_layout();fig.savefig(F/(name+'.png'),dpi=170);fig.savefig(F/(name+'.pdf'));plt.close(fig)
fig,ax=plt.subplots(figsize=(12,3));ax.axis('off');labels=['RGB-D input','One segmenter\nboxes + union mask','Native ORB/matching\nPnP when applicable','C3 association\nfilter + fallback','Native g2o\nTracking/Mapping']
for i,t in enumerate(labels):
 ax.text(.1+.2*i,.6,t,ha='center',va='center',bbox=dict(boxstyle='round',fc='#e0edf6'),transform=ax.transAxes)
 if i<4:ax.annotate('',xy=(.2+.2*i,.6),xytext=(.17+.2*i,.6),xycoords='axes fraction',arrowprops=dict(arrowstyle='->'))
ax.text(.02,.1,'M3 actual order. PnP only on native applicable paths; no extra edges or GT decisions.',transform=ax.transAxes);save(fig,'01_ACTUAL_ARCHITECTURE')
for key,name,yl in [('ate_m','02_DYNAMIC_ATE','ATE RMSE (m)'),('tracking_rate','03_TRACKING_RATE','Tracking fraction')]:
 fig,axs=plt.subplots(1,3,figsize=(13,4))
 for ax,seq in zip(axs,seqs[2:]):
  for j,a in enumerate(arms):
   v=get(seq,a,key)
   if len(v):ax.bar(j,v.mean(),yerr=v.std(ddof=1)if len(v)>1 else 0,color=colors[j],capsize=3)
  ax.set_xticks(range(4));ax.set_xticklabels(arms);ax.set_title(seq);ax.set_ylabel(yl)
  if key=='ate_m':ax.set_yscale('log')
  else:ax.set_ylim(0,1.05)
 fig.suptitle('Independent complete runs; bars mean, error bars sample SD');save(fig,name)
# Fixed, preselected representative: walking_xyz R1. Common valid input indices for trajectories.
matched={};frames={};m.ROOT=O/'RUNS'
for a in arms:
 d=m.ROOT/('FULL_3_walking_xyz_'+a+'_R1');j=json.loads((d/'identity.json').read_text());m.GT=Path(j['argv'][3])/'groundtruth.txt';t,g=m.load_gt();f,z=m.load_run(d.name,t,g);frames[a]=f;matched[a]={i:x for i,x in z.items()if f[i]['tracking_ok']}
keys=sorted(set.intersection(*(set(z)for z in matched.values())))
def aligned(z,kk):
 e=np.array([z[i][0][:3,3]for i in kk]);g=np.array([z[i][1][:3,3]for i in kk]);u,_,vt=np.linalg.svd((e-e.mean(0)).T@(g-g.mean(0)));v=np.eye(3);v[-1,-1]=np.linalg.det(vt.T@u.T);rot=vt.T@v@u.T;return(rot@(e-e.mean(0)).T).T+g.mean(0),g
if len(keys)>=3:
 fig,ax=plt.subplots(figsize=(7,6))
 for a,c in zip(arms,colors):e,g=aligned(matched[a],keys);ax.plot(e[:,0],e[:,1],label=a,color=c)
 ax.plot(g[:,0],g[:,1],'k--',label='GT');ax.set_aspect('equal');ax.legend();ax.set_xlabel('reference x (m)');ax.set_ylabel('reference y (m)');ax.set_title('walking_xyz R1, common frames, individual SE(3), shared axes');save(fig,'04_REAL_TRAJECTORIES')
fig,ax=plt.subplots(figsize=(11,4))
for a,c in zip(arms,colors):
 kk=sorted(matched[a]);e,g=aligned(matched[a],kk);ax.plot(kk,np.linalg.norm(e-g,axis=1),label=a,color=c)
ax.set_xlabel('input frame index');ax.set_ylabel('aligned position error (m)');ax.legend();ax.set_title('walking_xyz R1; pointwise error, not independent per-frame ATE');save(fig,'05_POSITION_ERROR_OVER_TIME')
fig,axs=plt.subplots(3,1,figsize=(11,7))
for ax,seq in zip(axs,seqs[2:]):
 for j,(a,c)in enumerate(zip(arms,colors)):
  f=[json.loads(x)for x in(O/'RUNS'/('FULL_'+seq+'_'+a+'_R1')/'frames.jsonl').read_text().splitlines()];ax.step([x['input_index']for x in f],[j+.7*int(x['tracking_ok'])for x in f],where='post',label=a,color=c)
 ax.set_title(seq+' R1, vertical offsets distinguish arms');ax.set_ylabel('OK=upper level');ax.legend(ncol=4)
axs[-1].set_xlabel('input frame index');save(fig,'06_TRACKING_LOSS_RECOVERY')
# Fixed index100, no cherry-picking by accuracy.
d=O/'RUNS/FULL_3_walking_xyz_M3_R1';j=json.loads((d/'identity.json').read_text());lines=[x.split()for x in Path(j['argv'][4]).read_text().splitlines()if x.strip()and not x.startswith('#')];image=cv2.cvtColor(cv2.imread(str(Path(j['argv'][3])/lines[100][1])),cv2.COLOR_BGR2RGB);mask=cv2.imread(str(d/'seg_100.mask.png'),0)
fig,axs=plt.subplots(1,3,figsize=(13,4));axs[0].imshow(image);axs[0].set_title('Current RGB, fixed frame100');axs[1].imshow(image)
# Same segmentation model box output, not detector-model conflation.
from matplotlib.patches import Rectangle
for line in(d/'seg_100.response').read_text().splitlines()[1:]:
 x1,y1,x2,y2,cls=map(float,line.split());axs[1].add_patch(Rectangle((x1,y1),x2-x1,y2-y1,fill=False,edgecolor='red',linewidth=1))
axs[1].set_title('Same-model person boxes');axs[2].imshow(image);layer=np.zeros((*mask.shape,4));layer[:,:,0]=1;layer[:,:,3]=(mask>0)*.4;axs[2].imshow(layer);axs[2].set_title('Same-model union mask (not motion GT)')
for ax in axs:ax.axis('off')
save(fig,'07_BOX_MASK_VISUALIZATION')
fig,axs=plt.subplots(1,2,figsize=(12,4));cost=list(csv.DictReader((O/'10_COMPUTATIONAL_COST_RESULTS.csv').open()))
for j,a in enumerate(arms):
 v=np.array([float(r['total_mean_ms'])for r in R if r['arm']==a]);axs[0].bar(j,v.mean(),color=colors[j]);axs[0].set_xticks(range(4));axs[0].set_xticklabels(arms)
for j,a in enumerate(['M2','M3']):
 v=[float(x['mean'])for x in cost if x['arm']==a and x['component']=='SEG_write_ms'];axs[1].bar(j,np.mean(v),color=colors[j+2])
axs[0].set_title('End-to-end ms/frame (all sequences descriptive)');axs[1].set_title('Output write ms/call (nested, not additive)');axs[1].set_xticks([0,1]);axs[1].set_xticklabels(['M2','M3']);save(fig,'08_COST_INTERVALS')
for xx,name,label in [('total_mean_ms','09_ACCURACY_COST','Mean end-to-end ms/frame'),('tracking_rate','10_ACCURACY_COVERAGE','Tracking fraction')]:
 fig,axs=plt.subplots(1,3,figsize=(13,4))
 for ax,seq in zip(axs,seqs[2:]):
  for a,c in zip(arms,colors):
   x,y=get(seq,a,xx),get(seq,a,'ate_m')
   if len(x)and len(y):ax.scatter(x.mean(),y.mean(),color=c,label=a);ax.annotate(a,(x.mean(),y.mean()),xytext={'M0':(4,-12),'M1':(-12,-15),'M2':(-15,8),'M3':(-15,12)}[a],textcoords='offset points')
  ax.set_title(seq);ax.set_yscale('log');ax.set_xlabel(label);ax.set_ylabel('ATE RMSE m')
 save(fig,name)
fig,axs=plt.subplots(1,5,figsize=(16,4))
for ax,seq in zip(axs,seqs):
 for j,(a,c)in enumerate(zip(arms,colors)):
  v=get(seq,a,'ate_m');ax.scatter(np.full(len(v),j)+np.linspace(-.1,.1,len(v)),v,color=c)
 ax.set_xticks(range(4));ax.set_xticklabels(arms);ax.set_title(seq,fontsize=9);ax.set_yscale('log');ax.set_ylabel('ATE RMSE m')
fig.suptitle('Each dot is an independent complete run; missing metrics not zero-filled');save(fig,'11_RUN_DISTRIBUTIONS')
fig,axs=plt.subplots(1,3,figsize=(13,4))
for ax,key in zip(axs,['ate_m','tracking_rate','total_mean_ms']):
 for j,(a,b)in enumerate([('M1','M0'),('M2','M1'),('M3','M2')]):
  ys=[]
  for seq in seqs:
   x,y=get(seq,a,key),get(seq,b,key);ys.append((x.mean()-y.mean())*(100 if key=='tracking_rate'else 100/y.mean()))
  ax.plot(range(5),ys,marker='o',label=a+' vs '+b)
 ax.axhline(0,color='gray');ax.set_xticks(range(5));ax.set_xticklabels(seqs,rotation=50,ha='right',fontsize=8);ax.set_title(key+(' change pp'if key=='tracking_rate'else' change %'));ax.legend(fontsize=7)
fig.suptitle('Method-level ablations; M1/M2 use different networks');save(fig,'12_ABLATION_EFFECTS')
print('FIGURES_COMPLETE',len(list(F.glob('*.png'))))
