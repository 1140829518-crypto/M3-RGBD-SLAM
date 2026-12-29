"""Read-only frozen-run reconstruction. Writes only the manuscript bundle."""
from pathlib import Path
import csv,json,hashlib,importlib.util,re,bisect
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
O=Path(__file__).resolve().parents[1]
W=(Path(__import__('os').environ['M3_EVIDENCE_ROOT']) / '')
B=W/'IBGPR_PUBLIC_BASELINE_COMPLETION_20261218_01'; A=W/'M3_FINAL_ISOLATED_MASK_VS_BBOX_VALIDATION_20261219_01'; D=W/'M3_FINAL_DYNAPIX_PUBLIC_BASELINE_REPRODUCTION_20261220_01'
F=O/'07_FINAL_FIGURES/TRAJECTORY_COMPARISONS'; (F/'INPUT_CSV').mkdir(exist_ok=True); (F/'ALL_REPEATS').mkdir(exist_ok=True)
def module(name,p):
 s=importlib.util.spec_from_file_location(name,p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
m=module('frozen',W/'IBGPR_STAGE14_FINAL_ONLINE_VALIDATION/CODE/metrics_readonly.py'); d=module('dynapix',D/'CODE/evaluate_dynapix.py')
def read(p):return list(csv.DictReader(p.open()))
def write(p,rows):
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
plt.rcParams.update({'font.family':'DejaVu Sans','font.size':9,'axes.titlesize':10,'axes.labelsize':9,'legend.fontsize':9,'pdf.fonttype':42,'ps.fonttype':42,'lines.linewidth':1.1,'axes.spines.top':False,'axes.spines.right':False})
colors={'GT':'black','M3':'#d62728','M0':'#808080','ORB_SLAM2':'#1864ab','ORB_SLAM3':'#7b2cbf','DynaSLAM_G':'#e58a00','DynaSLAM_NG':'#208b3a','DynaPix':'#00a4b4','BBOX':'#1864ab','MASK':'#d62728'}
styles={'GT':'-','M3':'-','M0':'--','ORB_SLAM2':'--','ORB_SLAM3':'-.','DynaSLAM_G':'--','DynaSLAM_NG':'-','DynaPix':'-.','BBOX':'--','MASK':'-'}
labels={'M3':'M3 (Ours)','ORB_SLAM2':'ORB-SLAM2','ORB_SLAM3':'ORB-SLAM3','DynaSLAM_G':'DynaSLAM-G*','DynaSLAM_NG':'DynaSLAM-NG*','GT':'Ground truth'}
seqs=['1_desk','1_rpy','3_walking_xyz','3_walking_rpy','3_walking_halfsphere','rgbd_bonn_person_tracking','rgbd_bonn_synchronous']
names=['fr1_desk','fr1_rpy','walking_xyz','walking_rpy','halfsphere','Bonn person_tracking','Bonn synchronous']; sn=dict(zip(seqs,names))
order=['M0','ORB_SLAM2','ORB_SLAM3','DynaSLAM_G','DynaSLAM_NG','DynaPix','M3']
runs={};manifest=[];checks=[];hashes={}
def gt_support(frames,st,g):
 out={};previous=-1
 for f in frames:
  t=f['timestamp'];pos=bisect.bisect_left(st,t);choices=[j for j in (pos-1,pos) if 0<=j<len(st)]
  if not choices:continue
  j=min(choices,key=lambda j:abs(st[j]-t))
  if abs(st[j]-t)>=.02 or j<=previous:continue
  previous=j;out[f['input_index']]=(g[j],t)
 return out
def add(row,arm=False):
 p=Path(row['run_directory']) if not arm else A/'RUNS'/row['run_id'];id=p.name;seq=row['sequence'];method=row['method'] if not arm else row['arm']
 ident=json.loads((p/'identity.json').read_text());gt=Path(ident['argv'][3])/'groundtruth.txt'
 m.ROOT=p.parent;m.GT=gt;st,g=m.load_gt();frames,z=m.load_run(id,st,g);z={i:x for i,x in z.items() if frames[i]['tracking_ok']}
 observed=m.metrics(z)['ate_m']['rmse'];ref=float(row['ate_m'] if not arm else row['ate_rmse_m']);assert abs(observed-ref)<1e-10,(id,observed,ref)
 rep=int(row['repeat']) if arm else int((re.search(r'_R([0-9]+)(?:_|$)',id) or re.search(r'_([1-5])$',id)).group(1))
 entry=dict(seq=seq,method=method,rep=rep,z=z,frames=frames,path=p,gt_full=gt_support(frames,st,g));runs[id]=entry
 checks.append(dict(run_id=id,recorded_ate=ref,recomputed_ate=observed,absolute_difference=abs(observed-ref),status='MATCH'))
 manifest.append(dict(run_id=id,sequence=seq,method=method,repeat=rep,representative=rep==1,scope='isolated_ablation' if arm else ('descriptive_partial_cohort' if method=='ORB_SLAM3' and seq=='3_walking_xyz' else 'qualified'),raw_trajectory=str(p/'frames.jsonl'),sha256=sha(p/'frames.jsonl'),ground_truth=str(gt),ground_truth_sha256=sha(gt),alignment='SE3 no scale; monotonic unique GT <20ms; successful tracking only'))
 for q in [p/'identity.json',p/'result.json',gt]:hashes[str(q)]=sha(q)
for row in read(B/'RUN_LEVEL_UNIFIED_METRICS.csv'):add(row)
for row in read(A/'04_FULL_RUN_RESULTS.csv'):add(row,True)
for rep in range(1,6):
 p=D/'RUNS'/f'DYNAPIX_3_walking_halfsphere_R{rep}';z=d.match_gt(d.load_dynapix(p),d.parse_gt());id=p.name
 runs[id]=dict(seq='3_walking_halfsphere',method='DynaPix',rep=rep,z=z,frames=None,path=p,gt_full=next(r['gt_full'] for r in runs.values() if r['seq']=='3_walking_halfsphere'))
 ref=next(r for r in read(D/'DYNAPIX_M3_HALFSPHERE_RUN_METRICS.csv') if r.get('run_id')==id)
 checks.append(dict(run_id=id,recorded_ate=ref.get('ate_m'),recomputed_ate=m.metrics(z)['ate_m']['rmse'],status='RECONSTRUCTED_NATIVE_TUM_TRAJECTORY'))
 manifest.append(dict(run_id=id,sequence='3_walking_halfsphere',method='DynaPix',repeat=rep,representative=rep==1,scope='DESCRIPTIVE_ONLY_precomputed_probability_GT_generation',raw_trajectory=str(p/'CameraTrajectory.txt'),sha256=sha(p/'CameraTrajectory.txt'),ground_truth=str(d.GT),ground_truth_sha256=sha(d.GT),alignment='SE3 no scale; monotonic unique GT <20ms'))

def aligned(z,indices=None):
 keys=sorted(z if indices is None else set(z)&set(indices));e=np.array([z[i][0][:3,3] for i in keys]);g=np.array([z[i][1][:3,3] for i in keys]);ec=e.mean(0);gc=g.mean(0)
 u,s,v=np.linalg.svd((e-ec).T@(g-gc));c=np.eye(3);c[-1,-1]=np.linalg.det(v.T@u.T);r=v.T@c@u.T;x=(r@(e-ec).T).T+gc
 return np.array(keys),x,g,np.array([z[i][2] for i in keys])
def line(ax,k,x,method,dims=(0,1),label=True):
 segments=np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)
 for j,sg in enumerate(segments):
  if len(sg)==0:continue
  kw=dict(color=colors[method],ls=styles[method],lw=1.5 if method in ('M3','MASK') else .85 if method=='GT' else 1.0,zorder=8 if method=='GT' else 3,label=labels.get(method,method) if label and j==0 else None)
  ax.plot(*[x[sg,q] for q in dims],**kw)
def entries(seq,rep=1,ablation=False):return [(id,r) for id,r in runs.items() if r['seq']==seq and r['rep']==rep and (r['method'] in ('BBOX','MASK'))==ablation]
def panel(ax,es,common=False,title='',indices=None):
 ix=indices if indices is not None else (set.intersection(*[set(r['z']) for _,r in es]) if common else None)
 # Full GT is the union of matched input timestamps, not a smoothed line.
 gz={i:v for _,r in es for i,v in r['gt_full'].items()};kg=sorted(gz if ix is None else ix);gg=np.array([gz[i][0][:3,3] for i in kg]);line(ax,np.array(kg),gg,'GT')
 for id,r in sorted(es,key=lambda t:order.index(t[1]['method']) if t[1]['method'] in order else (8 if t[1]['method']=='BBOX' else 9)):
  k,x,g,t=aligned(r['z'],ix);line(ax,k,x,r['method'])
 ax.set(xlabel='x (m)',ylabel='y (m)',title=title);ax.set_aspect('equal',adjustable='datalim');ax.grid(True,alpha=.18)
 return ix

def save(fig,name):
 for ext in ('pdf','eps','png'):fig.savefig(F/f'{name}.{ext}',dpi=400,bbox_inches='tight',facecolor='white')
 plt.close(fig)
for seq in seqs:
 gtref=next(r['gt_full'] for r in runs.values() if r['seq']==seq)
 write(F/'INPUT_CSV'/f'GROUND_TRUTH_{seq}.csv',[dict(input_index=i,timestamp=v[1],gt_x=v[0][0,3],gt_y=v[0][1,3],gt_z=v[0][2,3]) for i,v in sorted(gtref.items())])
# Per-run CSV and all repeats, all full-support poses and raw tracking states.
for id,r in runs.items():
 k,x,g,t=aligned(r['z']);rows=[dict(run_id=id,sequence=r['seq'],method=r['method'],input_index=int(i),timestamp=float(t[j]),aligned_x=x[j,0],aligned_y=x[j,1],aligned_z=x[j,2],gt_x=g[j,0],gt_y=g[j,1],gt_z=g[j,2],ate_m=float(np.linalg.norm(x[j]-g[j])),segment_start=bool(j==0 or k[j]-k[j-1]!=1)) for j,i in enumerate(k)]
 write(F/'INPUT_CSV'/f'{id}_full.csv',rows)
 if r['frames'] is not None:write(F/'INPUT_CSV'/f'{id}_tracking.csv',[dict(input_index=f['input_index'],timestamp=f['timestamp'],tracking_ok=f['tracking_ok'],tracking_state=f['tracking_state'],pose_available=f['pose_available']) for f in r['frames']])
with PdfPages(F/'SUPPLEMENT_ALL_QUALIFIED_REPEATS.pdf') as pdf:
 for seq in seqs:
  for rep in sorted({r['rep'] for r in runs.values() if r['seq']==seq and r['method'] not in ('MASK','BBOX')}):
   es=entries(seq,rep);fig,axs=plt.subplots(1,2,figsize=(10,4.8));panel(axs[0],es,title=f'(a) {sn[seq]} — R{rep}, full');panel(axs[1],es,True,title='(b) Shared valid input indices')
   h,l=axs[0].get_legend_handles_labels();fig.legend(h,l,loc='lower center',ncol=4,frameon=False);fig.subplots_adjust(bottom=.22,wspace=.35);pdf.savefig(fig);fig.savefig(F/'ALL_REPEATS'/f'{seq}_R{rep}.png',dpi=180);plt.close(fig)
# Main figure groups and explicit common-support CSVs.
for tag,ss in [('A',seqs[:2]),('B',seqs[2:5]),('C',seqs[5:])]:
 for common in (False,True):
  fig,axs=plt.subplots(1,len(ss),figsize=(7.1,3.7),squeeze=False)
  for j,seq in enumerate(ss):
   es=entries(seq);ix=panel(axs[0,j],es,common,title=f'({chr(97+j)}) {sn[seq]}')
   if common:
    for id,r in es:
     k,x,g,t=aligned(r['z'],ix);write(F/'INPUT_CSV'/f'{id}_common_ALL_R1.csv',[dict(input_index=int(i),timestamp=t[v],x=x[v,0],y=x[v,1],z=x[v,2],gt_x=g[v,0],gt_y=g[v,1],gt_z=g[v,2]) for v,i in enumerate(k)])
  handles={}
  for ax in axs[0]:
   h,l=ax.get_legend_handles_labels();handles.update(zip(l,h))
  fig.legend(handles.values(),handles.keys(),loc='lower center',ncol=4,frameon=False);fig.subplots_adjust(bottom=.26,wspace=.55);save(fig,f'FIG_{tag}_{"COMMON" if common else "FULL"}_R1')
# DynaPix-specific XY, 3D, errors; same R1 and common support.
es=[(id,r) for id,r in entries(seqs[4]) if r['method'] in ('DynaPix','M3')]
fig,axs=plt.subplots(1,2,figsize=(7.1,3.7));panel(axs[0],es,title='(a) Full valid trajectories');panel(axs[1],es,True,title='(b) Common valid inputs');h,l=axs[0].get_legend_handles_labels();fig.legend(h,l,loc='lower center',ncol=3,frameon=False);fig.subplots_adjust(bottom=.2,wspace=.5);save(fig,'FIG_D_XY_R1')
fig=plt.figure(figsize=(7.1,3.7));ax=fig.add_subplot(121,projection='3d');a2=fig.add_subplot(122)
for j,(id,r) in enumerate(es):
 k,x,g,t=aligned(r['z']);line(ax,k,x,r['method'],(0,1,2));
 if j==0:line(ax,k,g,'GT',(0,1,2))
 for n,sg in enumerate(np.split(np.arange(len(k)),np.where(np.diff(k)!=1)[0]+1)):
  a2.plot(t[sg]-t[0],np.linalg.norm(x[sg]-g[sg],axis=1),color=colors[r['method']],ls=styles[r['method']],lw=1,label=labels.get(r['method'],r['method']) if n==0 else None)
xyz=np.vstack([aligned(r['z'])[1] for _,r in es]+[aligned(es[0][1]['z'])[2]]);c=(xyz.max(0)+xyz.min(0))/2;radius=np.ptp(xyz,axis=0).max()/2
ax.set(xlim=(c[0]-radius,c[0]+radius),ylim=(c[1]-radius,c[1]+radius),zlim=(c[2]-radius,c[2]+radius),xlabel='x (m)',ylabel='y (m)',zlabel='z (m)',title='(a) Equal-scale 3D');ax.set_box_aspect((1,1,1));a2.set(xlabel='Elapsed time (s)',ylabel='Absolute translation error (m)',title='(b) Full-support SE(3) error');a2.legend(frameon=False);fig.tight_layout();save(fig,'FIG_D_3D_ERROR_R1')
# Ablation: retain preregistered all-ten-run common indices rather than pairwise only.
ess=[seqs[3],seqs[4],seqs[6]]
for common in (False,True):
 fig,axs=plt.subplots(1,3,figsize=(7.1,3.7))
 for j,seq in enumerate(ess):
  es=entries(seq,ablation=True);ix=set.intersection(*[set(r['z']) for r in runs.values() if r['seq']==seq and r['method'] in ('BBOX','MASK')]) if common else None
  panel(axs[j],es,common,title=f'({chr(97+j)}) {sn[seq]}',indices=ix)
  if common:
   for id,r in es:
    k,x,g,t=aligned(r['z'],ix);write(F/'INPUT_CSV'/f'{id}_common_10RUNS.csv',[dict(input_index=int(i),timestamp=t[v],x=x[v,0],y=x[v,1],z=x[v,2],gt_x=g[v,0],gt_y=g[v,1],gt_z=g[v,2]) for v,i in enumerate(k)])
 h,l=axs[0].get_legend_handles_labels();fig.legend(h,l,loc='lower center',ncol=3,frameon=False);fig.subplots_adjust(bottom=.22,wspace=.55);save(fig,f'FIG_E_{"COMMON" if common else "FULL"}_R1')
fig,axs=plt.subplots(3,1,figsize=(7.1,4.5))
for j,seq in enumerate(ess):
 for id,r in entries(seq,ablation=True):
  frames=r['frames'];t=np.array([f['timestamp'] for f in frames]);t-=t[0];y=0 if r['method']=='BBOX' else 1
  # complete input timeline: gray background, successful support color; red ticks are native LOST.
  axs[j].scatter(t,np.full(len(t),y),c='#dedede',s=6,marker='s',rasterized=False)
  good=np.array([bool(f['tracking_ok']) for f in frames]);lost=np.array([int(f['tracking_state'])==3 for f in frames]);axs[j].scatter(t[good],np.full(sum(good),y),c=colors[r['method']],s=6,marker='s');axs[j].scatter(t[lost],np.full(sum(lost),y-.15),c='black',s=4,marker='|')
 axs[j].set(yticks=[0,1],yticklabels=['BBOX','MASK'],ylim=(-.4,1.4),title=f'({chr(97+j)}) {sn[seq]}',xlabel='Elapsed input time (s)')
fig.tight_layout();save(fig,'FIG_E_TRACKING_R1')
with PdfPages(F/'SUPPLEMENT_ABLATION_ALL_REPEATS.pdf') as pdf:
 for seq in seqs[2:]:
  for rep in range(1,6):
   es=entries(seq,rep,True);fig,axs=plt.subplots(1,2,figsize=(10,4.5));panel(axs[0],es,title=f'{sn[seq]} R{rep}: full');ix=set.intersection(*[set(r['z']) for r in runs.values() if r['seq']==seq and r['method'] in ('BBOX','MASK')]);panel(axs[1],es,True,title='Common to all ten runs',indices=ix);h,l=axs[0].get_legend_handles_labels();fig.legend(h,l,loc='lower center',ncol=3);fig.subplots_adjust(bottom=.2,wspace=.4);pdf.savefig(fig);plt.close(fig)
write(F/'TRAJECTORY_RUN_MANIFEST.csv',manifest);write(F/'FROZEN_METRIC_RECONSTRUCTION_CHECK.csv',checks)
(F/'SOURCE_SHA256SUMS').write_text('\n'.join(f'{h}  {p}' for p,h in sorted(hashes.items()))+'\n')
(F/'TRAJECTORY_FIGURE_PROVENANCE.md').write_text('''# Trajectory figure protocol\nAll representative panels use repetition R1, chosen uniformly before plotting. All eligible repeats are shown in the supplementary PDFs. Native estimates are read from archived frames.jsonl (returned Tcw inverted to Twc) or native DynaPix CameraTrajectory.txt. Each source and GT is hashed in the manifest. No SLAM is executed.\n\nAlignment is rigid SE(3) without scale, monotonic unique nearest GT within strictly 20 ms, matching the frozen evaluator. Full support includes only tracking-successful poses with GT. Common panels refit separately on the explicit shared index set. Public common panels use the intersection of the displayed R1 methods, whereas the MASK/BBOX panels use the preregistered intersection across all ten ablation runs. These plotting supports must not be substituted for the published pairwise ten-run metric cohorts. CSVs retain indices. Every line is broken at a nonconsecutive input index; no smoothing, interpolation, best-run selection or gap connection is performed. Full-panel GT is independently associated to the complete input timestamp list even where every method loses tracking; unavailable GT points are not invented. Common panels restrict GT to their explicit shared indices. XY is the common projection throughout; DynaPix 3D uses equal scales.\n\nORB-SLAM3 walking_xyz R1 is a certified single-map trajectory from the descriptive three-valid-run subset; no blocked map coordinates are joined. Other unavailable ORB-SLAM3 sequences are omitted. DynaPix appears only on halfsphere and is DESCRIPTIVE_ONLY because of offline probability generation and GT provenance limitations. G and NG are disclosed compatible ports; NG excludes original Mask R-CNN precomputation from SLAM timing.\n\nFig A: TUM static; B: TUM dynamic; C: Bonn; D: DynaPix/M3 halfsphere; E: isolated MASK/BBOX. Full and common variants are separate. Tracking charts show successful inputs in color, other inputs in gray, native LOST state in black ticks; not all nontracking states are LOST. The interrupted MASK R3 halfsphere record is not counted; its authorized infrastructure-replacement ID is explicit in the manifest.\n''')
print(json.dumps({'runs':len(runs),'metric_checks':len(checks),'figures':len(list(F.glob('*.pdf'))),'manifest_rows':len(manifest)}))
