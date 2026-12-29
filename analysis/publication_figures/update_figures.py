from pathlib import Path
import csv,json,zipfile,io,shutil
import numpy as np
from PIL import Image
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import MaxNLocator
O=Path(Path('/tmp/M3_MANUSCRIPT_CURRENT_PATH.txt').read_text());R=O.parent/'M3_FINAL_ORBSLAM3_PUBLIC_BASELINE_COMPLETION_20261221_01';F=O/'FIGURES';I=F/'INPUT_CSV';I.mkdir(exist_ok=True)
B=Path(__import__('os').environ['M3_FIGURE_EVIDENCE_ROOT']);Z=B/'PUBLICATION_QUALITY_20261220_01/07_FIGURES'
rd=lambda p:list(csv.DictReader(Path(p).open()))
shutil.copytree(R/'09_FINAL_TRAJECTORY_FIGURES/INPUT_CSV',I,dirs_exist_ok=True)
for n in ['COMMON_SUPPORT_MANIFEST.csv','TRAJECTORY_SOURCE_MANIFEST.csv']:shutil.copy2(R/'09_FINAL_TRAJECTORY_FIGURES'/n,F/n)
with zipfile.ZipFile(O/'SOURCE_SNAPSHOT/01_M3_ENGLISH_STYLE_RESTORED.docx') as z:
 dims={}
 for j in range(1,13):
  b=z.read('word/media/image'+str(j)+'.png');(F/('Fig'+str(j)+'.png')).write_bytes(b);dims[j]=Image.open(io.BytesIO(b)).size
C={'GT':'black','M3':'#d62728','M0':'#808080','ORB_SLAM2':'#1864ab','ORB_SLAM3':'#7b2cbf','DynaSLAM_G':'#e58a00','DynaSLAM_NG':'#208b3a','DynaPix':'#00a4b4'};LS={'GT':'-','M3':'-','M0':'--','ORB_SLAM2':'--','ORB_SLAM3':'-.','DynaSLAM_G':'--','DynaSLAM_NG':'-','DynaPix':'-.'};LAB={'GT':'Ground truth','M3':'M3 (Ours)','M0':'M0','ORB_SLAM2':'ORB-SLAM2','ORB_SLAM3':'ORB-SLAM3','DynaSLAM_G':'DynaSLAM-G','DynaSLAM_NG':'DynaSLAM-NG','DynaPix':'DynaPix*'}
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':11,'axes.labelsize':11,'axes.titlesize':10,'legend.fontsize':9.5,'pdf.fonttype':42,'ps.fonttype':42,'axes.spines.top':False,'axes.spines.right':False})
N={'1_desk':'fr1_desk','1_rpy':'fr1_rpy','3_walking_xyz':'walking_xyz','3_walking_rpy':'walking_rpy','3_walking_halfsphere':'walking_halfsphere','rgbd_bonn_person_tracking':'Bonn person_tracking','rgbd_bonn_synchronous':'Bonn synchronous'}
def save(fig,j):
 for ext in ['png','pdf','eps']:fig.savefig(F/('Fig'+str(j)+'.'+ext),dpi=650,facecolor='white')
 plt.close(fig)
def line(ax,k,x,m,label=True):
 for j,seg in enumerate(np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)):
  if len(seg):ax.plot(x[seg,0],x[seg,1],color=C[m],ls=LS[m],lw=1.8 if m=='M3' else 1.0,label=LAB[m] if j==0 and label else None,zorder=6 if m=='GT' else 4)
def data(s,m):
 p=I/(s+'_'+m+'_FULL_PLOTTED.csv')
 if not p.exists():return None
 rr=rd(p);return np.array([int(x['input_index']) for x in rr]),np.array([[float(x[k]) for k in ['aligned_x','aligned_y','aligned_z']] for x in rr])
def ground(s):
 rr=rd(I/('GROUND_TRUTH_'+s+'.csv'));return np.array([int(x['input_index']) for x in rr]),np.array([[float(x[k]) for k in ['gt_x','gt_y','gt_z']] for x in rr])
def legend(fig,axs):
 h={}
 for ax in axs:
  hh,ll=ax.get_legend_handles_labels();h.update(zip(ll,hh))
 fig.legend(h.values(),h.keys(),loc='lower center',ncol=4,frameon=False,bbox_to_anchor=(.50,.008))
def axstyle(ax,title):
 ax.set(xlabel='x (m)',ylabel='y (m)',title=title);ax.set_aspect('equal',adjustable='datalim');ax.grid(True,color='#ddd',lw=.5);ax.xaxis.set_major_locator(MaxNLocator(4));ax.yaxis.set_major_locator(MaxNLocator(4));ax.tick_params(labelsize=9.5,pad=2)
for j,seqs in [(5,['3_walking_xyz','3_walking_rpy','3_walking_halfsphere']),(6,['rgbd_bonn_person_tracking','rgbd_bonn_synchronous'])]:
 width=7.05;height=width*dims[j][1]/dims[j][0];fig,axs=plt.subplots(2,len(seqs),figsize=(width,height),squeeze=False)
 for col,s in enumerate(seqs):
  kg,g=ground(s)
  for row in range(2):
   ax=axs[row,col];line(ax,kg,g,'GT')
   for m in ['M0','ORB_SLAM2','ORB_SLAM3','DynaSLAM_G','DynaSLAM_NG','DynaPix','M3']:
    d=data(s,m)
    if d is not None:line(ax,*d,m)
   axstyle(ax,'('+chr(97+row*len(seqs)+col)+') '+(N[s] if row==0 else 'Detail'))
  z=next(x for x in rd(Z/'ZOOM_SELECTION.csv') if x['sequence']==s);lo=(float(z['xmin']),float(z['ymin']));hi=(float(z['xmax']),float(z['ymax']));axs[0,col].add_patch(Rectangle(lo,hi[0]-lo[0],hi[1]-lo[1],fill=False,ec='black',ls=':',lw=.9,zorder=20));axs[1,col].set_aspect('equal',adjustable='box');axs[1,col].set(xlim=(lo[0],hi[0]),ylim=(lo[1],hi[1]))
 legend(fig,axs.ravel());fig.subplots_adjust(left=.09,right=.985,bottom=.17,top=.94,wspace=.51,hspace=.62);save(fig,j)
T=rd(O/'RESULT_TABLES/SEVEN_METHOD_LONG_SUMMARY.csv');seqs=list(N);methods=['M0','ORB_SLAM2','ORB_SLAM3','DynaSLAM_G','DynaSLAM_NG','M3']
for j,keys,ylabs in [(10,['ate_m','tracking_rate'],['ATE RMSE (m)','Tracking coverage (%)']),(11,['rpe_t_m','rpe_r_deg'],['Translation RPE (m)','Rotation RPE (deg)'])]:
 fig,axs=plt.subplots(2,1,figsize=(7.05,7.05*dims[j][1]/dims[j][0]),sharex=True)
 for ax,key,lab in zip(axs,keys,ylabs):
  for k,m in enumerate(methods):
   xx=[];ys=[];ss=[];px=[];py=[];ps=[];pn=[]
   for i,s in enumerate(seqs):
    r=next(x for x in T if x['sequence']==s and x['method']==m and x['metric']==key)
    if not r['mean']:continue
    scale=100 if key=='tracking_rate' else 1;partial=(m=='ORB_SLAM3' and key!='tracking_rate' and r['metric_valid_runs']!='5');x=i+(k-2.5)*.12;y=float(r['mean'])*scale;sd=float(r['sample_sd'])*scale
    if partial:px.append(x);py.append(y);ps.append(sd);pn.append(r['metric_valid_runs'])
    else:xx.append(x);ys.append(y);ss.append(sd)
   ax.errorbar(xx,ys,yerr=ss,fmt='o',ms=3.7,color=C[m],capsize=2,label=LAB[m])
   if px:
    ax.errorbar(px,py,yerr=ps,fmt='D',ms=5,mfc='white',mec=C[m],ecolor=C[m],capsize=2)
    for x,y,n in zip(px,py,pn):ax.annotate('n='+n,(x,y),xytext=(3,7),textcoords='offset points',fontsize=8,color=C[m])
  ax.set_ylabel(lab,fontsize=12);ax.grid(True,color='#ddd',lw=.5);ax.tick_params(labelsize=11)
  if key=='ate_m':ax.set_yscale('log')
 axs[-1].set_xticks(range(7));axs[-1].set_xticklabels(['desk','fr1_rpy','walk_xyz','walk_rpy','halfsphere','Bonn person','Bonn sync'],fontsize=9.5)
 h,l=axs[0].get_legend_handles_labels();fig.legend(h,l,ncol=3,loc='upper center',frameon=False,bbox_to_anchor=(.5,.995),fontsize=10.5);fig.subplots_adjust(left=.12,right=.99,bottom=.10,top=.86,hspace=.15);save(fig,j)
shutil.copy2('/tmp/m3_update_figures.py',O/'CODE/update_figures.py')
(F/'FIGURE_UPDATE_SCOPE.md').write_text('Only Fig5, Fig6, Fig10 and Fig11 are regenerated from the newly evaluated raw-trajectory inputs and run-level statistics. Original embedded image bytes are retained for all other figure numbers. All Word drawing extents and anchors will remain unchanged. Pixels and PDF/EPS for regenerated figures use the original aspect ratio; GT zoom bounds are copied unchanged. ORB-SLAM3 walking_xyz R1 has no verified global online coordinate trajectory, so it is omitted from the unified overlay and appears separately in the supplement. Hollow purple diamonds explicitly show valid-subset n=2 or n=4 error estimates; they do not enter five-run best-value rankings. Tracking plots use all five complete processes. DynaPix remains halfsphere-only descriptive with original precomputed input. All representatives are R1. No SLAM/model/optimization executes.\n')
print('UPDATED FIGURES5,6,10,11; preserved other8 original images')
