from pathlib import Path
import json,csv,sys,itertools,hashlib
import numpy as np
import metrics_readonly as m
from scipy.spatial.transform import Rotation
O=Path(__file__).resolve().parents[1];m.ROOT=O/'RUNS';rows=[];matched={};per=[];native=[]
def write(name,rr):
 if not rr:return
 with(O/name).open('w',newline='')as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for x in rr for k in x)));w.writeheader();w.writerows(rr)
def evaluate(z):
 if len(z)<3:return dict(ate_m=None,ate_mean_m=None,ate_median_m=None,rpe_t_m=None,rpe_r_deg=None)
 v=m.metrics(z);return dict(ate_m=v['ate_m']['rmse'],ate_mean_m=v['ate_m']['mean'],ate_median_m=v['ate_m']['median'],rpe_t_m=v['rpe_translation_m']['rmse'],rpe_r_deg=v['rpe_rotation_deg']['rmse'])
for d in sorted(m.ROOT.iterdir()):
 if not(d/'result.json').exists():continue
 r=json.loads((d/'result.json').read_text());j=json.loads((d/'identity.json').read_text());m.GT=Path(j['argv'][3])/'groundtruth.txt';t,g=m.load_gt();f,z=m.load_run(d.name,t,g);okz={k:v for k,v in z.items()if f[k]['tracking_ok']};raw=d.joinpath('slam.log').read_text(errors='replace');resets=raw.count('System Reseting');matched[d.name]=okz
 a=dict(**r,tracking_rate=sum(x['tracking_ok']for x in f)/r['expected'],pose_available_frames=sum(x['pose_available']for x in f),gt_frames=len(okz),gt_coverage=len(okz)/r['expected'],initialized=any(x['tracking_ok']for x in f),lost_episodes=sum(x['tracking_state']==3 and(i==0 or f[i-1]['tracking_state']!=3)for i,x in enumerate(f)),recovery_transitions=sum(i>0 and f[i-1]['tracking_state']==3 and x['tracking_state']==2 for i,x in enumerate(f)),reset_count=resets,accuracy_status='NO_RESET_LOG_EVIDENCE'if not resets else'RESET_CHAIN_NOT_VERIFIED',total_mean_ms=np.mean([x['total_frame_ns']/1e6 for x in f]),total_median_ms=np.median([x['total_frame_ns']/1e6 for x in f]),total_p95_ms=np.percentile([x['total_frame_ns']/1e6 for x in f],95),tracking_mean_ms=np.mean([x['track_ns']/1e6 for x in f]),fps=len(f)/r['wall_s'],orbit_extraction_ms='NOT_MEASURED',matching_ms='NOT_MEASURED',localmapping_ms='NOT_MEASURED')
 a.update(evaluate(okz)if not resets else dict(ate_m=None,ate_mean_m=None,ate_median_m=None,rpe_t_m=None,rpe_r_deg=None));rows.append(a)
 calls=list(csv.DictReader((d/'stage12_filter.csv').open()))if(d/'stage12_filter.csv').exists()else[]
 a['native_optimization_calls']=len(calls);a['optimization_ms_sum']=sum(float(x['opt_ms'])for x in calls);a['optimization_nonzero_disposition_calls']=sum(int(x['disposition'])!=0 for x in calls)
 # Disposition is recorded, not automatically a native solver failure count.
 a['optimizer_failures']='NOT_SEPARATELY_VERIFIED';a['relocalization_success']='RECOVERY_TRANSITIONS_ONLY'
 for x in calls:native.append(dict(run_id=d.name,**x))
 for x in f:per.append(dict(run_id=d.name,sequence=r['sequence'],arm=r['arm'],phase=r['phase'],repeat=r['repeat'],input_index=x['input_index'],timestamp=x['timestamp'],tracking_state=x['tracking_state'],tracking_ok=x['tracking_ok'],total_ms=x['total_frame_ns']/1e6,tracking_ms=x['track_ns']/1e6,feature_count=x['feature_count'],associated_slot_count=x['associated_slot_count'],actual_seg=x['actual_seg']))
 out=[]
 for x in f:
  if not x['pose_available']:continue
  p=np.linalg.inv(np.asarray(x['returned_pose']).reshape(4,4));q=Rotation.from_matrix(p[:3,:3]).as_quat();out.append(' '.join(str(v)for v in[x['timestamp'],*p[:3,3],*q]))
 (d/'online_trajectory.tum').write_text('\n'.join(out)+'\n')
write('06_SMOKE_TEST_RESULTS.csv',[r for r in rows if r['phase']=='SMOKE']);write('07_FULL_SEQUENCE_RAW_RESULTS.csv',[r for r in rows if r['phase']=='FULL']);write('ANALYSIS/FRAME_LEVEL.csv',per);write('ANALYSIS/NATIVE_CALLS.csv',native)
common=[]
for a in rows:
 if a['arm']!='M3':continue
 for b in rows:
  if b['sequence']!=a['sequence']or b['repeat']!=a['repeat']or b['phase']!=a['phase']or b['arm']=='M3':continue
  zz=[matched[a['run_id']],matched[b['run_id']]];keys=set(zz[0])&set(zz[1]);c=dict(sequence=a['sequence'],phase=a['phase'],repeat=a['repeat'],reference=b['arm'],common_frames=len(keys),scope='matched input indices, not randomized matched map states')
  if not(a['reset_count']or b['reset_count']):
   for tag,z in zip(['M3',b['arm']],zz):c.update({tag+'_'+k:v for k,v in evaluate({i:z[i]for i in sorted(keys)}).items()})
  common.append(c)
write('ANALYSIS/COMMON_FRAME_COMPARISON.csv',common)
print('ANALYZED',len(rows))
for r in rows:print(r['run_id'],r['tracking_rate'],r['ate_m'],r['total_mean_ms'],r['reset_count'])
