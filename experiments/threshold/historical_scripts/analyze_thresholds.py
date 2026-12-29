from pathlib import Path
import csv,json,math,statistics,itertools,hashlib,importlib.util,sys
import numpy as np
O=Path(__file__).resolve().parents[1];INPUTS=json.loads((O/'CONFIG/INPUTS.json').read_text());CONFS=json.loads((O/'CONFIG/THRESHOLDS.json').read_text())
spec=importlib.util.spec_from_file_location('frozen_metrics',O/'CODE/metrics_readonly.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m);m.ROOT=O/'RUNS'
def write(p,rows):
 if not rows:return
 p=O/p;p.parent.mkdir(parents=True,exist_ok=True)
 with p.open('w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def evaluate(z):
 if len(z)<3:return dict(ate_m=None,rpe_t_m=None,rpe_r_deg=None,ate_n=len(z),rpe_pairs=0)
 q=m.metrics(z);return dict(ate_m=q['ate_m']['rmse'],rpe_t_m=q['rpe_translation_m']['rmse'],rpe_r_deg=q['rpe_rotation_deg']['rmse'],ate_n=len(z),rpe_pairs=q['rpe_translation_m']['count'])
def losses(frames):
 intervals=[];begin=None
 for i,x in enumerate(frames+[None]):
  lost=x is not None and x['tracking_state']==3
  if lost and begin is None:begin=i
  if not lost and begin is not None:
   a,b=frames[begin],frames[i-1];intervals.append(dict(start_input=a['input_index'],end_input=b['input_index'],start_ts=a['timestamp'],end_ts=b['timestamp'],lost_frames=i-begin,duration_span_s=b['timestamp']-a['timestamp']));begin=None
 return intervals
def align_positions(z):
 keys=sorted(z)
 est=np.array([z[i][0][:3,3] for i in keys]);gt=np.array([z[i][1][:3,3] for i in keys]);ec,gc=est.mean(0),gt.mean(0);u,s,vt=np.linalg.svd((est-ec).T@(gt-gc));D=np.eye(3);D[-1,-1]=np.linalg.det(vt.T@u.T);R=vt.T@D@u.T;fitted=(R@(est-ec).T).T+gc
 return keys,fitted,gt

def analyze():
 rows=[];allcalls=[];allframes=[];lossrows=[];matched={};manifest=list(csv.DictReader((O/'03_PREREGISTERED_RUN_MANIFEST.csv').open()));complete=True
 for original_reg in manifest:
  reg=dict(original_reg,planned_run_id=original_reg['run_id']);attempt_map=json.loads((O/'CONFIG/EXECUTION_ATTEMPT_MAP.json').read_text()) if (O/'CONFIG/EXECUTION_ATTEMPT_MAP.json').exists() else {};reg['run_id']=attempt_map.get(reg['run_id'],reg['run_id'])
  d=O/'RUNS'/reg['run_id'];rf=d/'result.json'
  if not rf.exists():rows.append(dict(**reg,run_status='NOT_STARTED'));complete=False;continue
  res=json.loads(rf.read_text());ident=json.loads((d/'identity.json').read_text())
  row=dict(**reg,run_status=res['status'],expected_frames=res['expected'],processed_frames=res.get('frames',0),exit_code=res.get('exit_code'),wall_s=res.get('wall_s'),peak_rss_mib=res.get('peak_rss_kib',0)/1024,library_sha=ident['lib_sha'],config_sha=ident['config_sha'],association_sha=ident['association_sha'])
  if res['status']!='COMPLETE_VALID':rows.append(row);complete=False;continue
  frames=[json.loads(x) for x in (d/'frames.jsonl').read_text().splitlines()];m.GT=Path(INPUTS[reg['sequence']]['groundtruth']);ts,gt=m.load_gt();_,z=m.load_run(d.name,ts,gt);z={k:v for k,v in z.items() if frames[k]['tracking_ok']};logs=(d/'slam.log').read_text(errors='replace');reset=logs.count('System Reseting');row['reset_count']=reset
  if reset:row['evaluation_status']='GLOBAL_EVALUATION_BLOCKED_RESET';z={}
  else:row['evaluation_status']='GLOBAL_VALID'
  matched[d.name]=z
  native=[]
  for f in frames:
   if not f['tracking_ok'] or not f['pose_available']:continue
   T=np.linalg.inv(np.asarray(f['returned_pose'],dtype=float).reshape(4,4));q=m.Rotation.from_matrix(T[:3,:3]).as_quat();native.append(' '.join(format(float(x),'.12f') for x in [f['timestamp'],*T[:3,3],*q]))
  (O/'TRAJECTORIES').mkdir(exist_ok=True);(O/'TRAJECTORIES'/(d.name+'_TWC_NATIVE.txt')).write_text('# Derived directly from raw returned Tcw; TrackingOK only, no SE3 alignment, no smoothing.\n'+'\n'.join(native)+'\n')
  vals=[x['total_frame_ns']/1e6 for x in frames];track=[x['track_ns']/1e6 for x in frames];calls=list(csv.DictReader((d/'threshold_support.csv').open()));n=len(calls);intcols=[k for k in calls[0] if k!='caller'];last={}
  for c in calls:
   q={k:int(v) if k in intcols else v for k,v in c.items()};q.update(run_id=d.name,sequence=reg['sequence'],config=reg['config'],repeat=reg['repeat']);q['potential_reject_slots']=q['before']-q['tentative_n'];q['rollback_with_rejections']=int(q['rollback'] and q['potential_reject_slots']>0);allcalls.append(q);last[int(c['input_index'])]=q
  loss=losses(frames);lossrows.extend(dict(run_id=d.name,sequence=reg['sequence'],config=reg['config'],**x) for x in loss)
  trackok=sum(x['tracking_ok'] for x in frames)
  row.update(tracking_frames=trackok,tracking_rate=trackok/len(frames),pose_frames=sum(x['pose_available'] for x in frames),gt_frames=len(z),gt_coverage=len(z)/len(frames),total_mean_ms=float(np.mean(vals)),total_p95_ms=float(np.percentile(vals,95)),tracking_mean_ms=float(np.mean(track)),tracking_p95_ms=float(np.percentile(track,95)),process_fps=len(frames)/res['wall_s'],optimization_calls=n,rollbacks=sum(int(c['rollback']) for c in calls),rollback_rate=sum(int(c['rollback']) for c in calls)/n,removed_slots=sum(int(c['removed']) for c in calls),lost_intervals=len(loss),lost_frames=sum(x['lost_frames'] for x in loss))
  row['rollback_with_rejection_calls']=sum(int(c['rollback']) and int(c['before'])>int(c['tentative_n']) for c in calls)
  row['rollback_without_rejection_calls']=row['rollbacks']-row['rollback_with_rejection_calls']
  row['rollback_preserved_slots']=sum(int(c['before'])-int(c['tentative_n']) for c in calls if int(c['rollback']))
  for k in ['before','tentative_n','tentative_c','tentative_z','after','optimizer_nonoutliers']:row[k+'_mean']=float(np.mean([int(c[k]) for c in calls]))
  for k in ['fail_n','fail_c','fail_z']:row[k+'_calls']=sum(int(c[k]) for c in calls)
  for b in range(8):row['fail_mask_'+str(b)+'_calls']=sum(int(c['fail_mask'])==b for c in calls)
  row.update(evaluate(z));rows.append(row)
  traj=[]
  if len(z)>=3:
   keys,p,g=align_positions(z)
   for k,x,y in zip(keys,p,g):traj.append(dict(run_id=d.name,input_index=k,timestamp=z[k][2],est_x=x[0],est_y=x[1],est_z=x[2],gt_x=y[0],gt_y=y[1],gt_z=y[2],ate_m=float(np.linalg.norm(x-y))))
  write('TRAJECTORIES/'+d.name+'_SE3_ALIGNED.csv',traj)
  for f in frames:
   q=dict(run_id=d.name,sequence=reg['sequence'],config=reg['config'],repeat=reg['repeat'],input_index=f['input_index'],timestamp=f['timestamp'],tracking_state=f['tracking_state'],tracking_ok=f['tracking_ok'],pose_available=f['pose_available'],feature_count=f['feature_count'],associated_slot_count=f['associated_slot_count'],tracking_ms=f['track_ns']/1e6,total_ms=f['total_frame_ns']/1e6,optimization_calls=sum(int(c['input_index'])==f['input_index'] for c in calls),last_optimizer_nonoutliers=last.get(f['input_index'],{}).get('optimizer_nonoutliers','NOT_AVAILABLE_NO_CALL'))
   allframes.append(q)
 write('04_FULL_RUN_RESULTS.csv',rows);write('05_SUPPORT_CALL_DIAGNOSTICS.csv',allcalls);write('06_FRAME_LEVEL_STATISTICS.csv',allframes);write('07_LOST_TRACKING_INTERVALS.csv',lossrows)
 valid=[r for r in rows if r['run_status']=='COMPLETE_VALID'];numeric=['ate_m','rpe_t_m','rpe_r_deg','tracking_rate','gt_coverage','tracking_mean_ms','tracking_p95_ms','total_mean_ms','total_p95_ms','process_fps','peak_rss_mib','optimization_calls','rollbacks','rollback_rate','removed_slots','lost_intervals','rollback_with_rejection_calls','rollback_without_rejection_calls','rollback_preserved_slots','before_mean','tentative_n_mean','tentative_c_mean','tentative_z_mean','after_mean','optimizer_nonoutliers_mean','fail_n_calls','fail_c_calls','fail_z_calls']+['fail_mask_'+str(b)+'_calls' for b in range(8)];summary=[]
 for seq in INPUTS:
  for cfg in CONFS:
   rr=[r for r in valid if r['sequence']==seq and r['config']==cfg];q=dict(sequence=seq,config=cfg,complete_runs=len(rr),planned_runs=5)
   for k in numeric:
    a=[float(r[k]) for r in rr if r.get(k) is not None];q[k+'_n']=len(a);q[k+'_mean']=float(np.mean(a)) if a else None;q[k+'_sd']=statistics.stdev(a) if len(a)>1 else None
   summary.append(q)
 write('08_CONFIGURATION_SUMMARY.csv',summary)
 common=[];indices=[]
 for seq in INPUTS:
  base=[r for r in valid if r['sequence']==seq and r['config']=='C0']
  for cfg in [c for c in CONFS if c!='C0']:
   group=[r for r in valid if r['sequence']==seq and r['config']==cfg];rr=base+group
   if len(base)!=5 or len(group)!=5 or any(not matched[r['run_id']] for r in rr):continue
   keys=set.intersection(*(set(matched[r['run_id']]) for r in rr))
   indices.extend(dict(sequence=seq,contrast=cfg+'_vs_C0',input_index=i) for i in sorted(keys))
   for r in rr:common.append(dict(sequence=seq,contrast=cfg+'_vs_C0',run_id=r['run_id'],config=r['config'],common_frames=len(keys),**evaluate({i:matched[r['run_id']][i] for i in keys})))
 write('09_COMMON_FRAME_RESULTS.csv',common);write('EVIDENCE/COMMON_INPUT_INDEX_SETS.csv',indices)
 return rows,summary,common,complete

def statistics_analysis(rows):
 rng=np.random.RandomState(301615);out=[];metrics=['ate_m','tracking_rate','rpe_t_m','rpe_r_deg','total_mean_ms','rollback_rate'];valid=[r for r in rows if r['run_status']=='COMPLETE_VALID']
 for seq in INPUTS:
  for cfg in [c for c in CONFS if c!='C0']:
   for metric in metrics:
    a=[r[metric] for r in valid if r['sequence']==seq and r['config']=='C0' and r.get(metric) is not None];b=[r[metric] for r in valid if r['sequence']==seq and r['config']==cfg and r.get(metric) is not None];q=dict(sequence=seq,contrast=cfg+'_minus_C0',config=cfg,metric=metric,n_C0=len(a),n_variant=len(b),primary=metric in ['ate_m','tracking_rate'],unit='independent complete SLAM process',paired=False,status='COMPLETE' if len(a)==len(b)==5 else 'INSUFFICIENT')
    if q['status']=='COMPLETE':
     a=np.array(a);b=np.array(b);diff=float(b.mean()-a.mean());eff=b[rng.randint(0,5,(10000,5))].mean(1)-a[rng.randint(0,5,(10000,5))].mean(1);sd=math.sqrt((a.var(ddof=1)+b.var(ddof=1))/2);g=(1-3/31)*diff/sd if sd else None
     q.update(C0_mean=float(a.mean()),C0_sd=float(a.std(ddof=1)),variant_mean=float(b.mean()),variant_sd=float(b.std(ddof=1)),mean_difference=diff,relative_difference_percent=100*diff/a.mean() if a.mean() else None,hedges_g=g,bootstrap_ci95_low=float(np.percentile(eff,2.5)),bootstrap_ci95_high=float(np.percentile(eff,97.5)),bootstrap_resamples=10000)
     if q['primary']:
      v=np.r_[a,b];extreme=0
      for ids in itertools.combinations(range(10),5):
       keep=np.zeros(10,bool);keep[list(ids)]=True;extreme+=abs(v[keep].mean()-v[~keep].mean())>=abs(diff)-1e-12
      q['exact_unpaired_permutation_p']=extreme/252
    out.append(q)
 primary=[r for r in out if r['primary']]
 if len(primary)==24 and all(r['status']=='COMPLETE' for r in primary):
  prev=0
  for i,r in enumerate(sorted(primary,key=lambda r:r['exact_unpaired_permutation_p'])):
   prev=max(prev,min(1,(24-i)*r['exact_unpaired_permutation_p']));r['holm_adjusted_p']=prev;r['holm_significant_005']=prev<.05
 else:
  for r in primary:r['holm_adjusted_p']='NOT_AVAILABLE_INCOMPLETE_FAMILY'
 write('10_RUN_LEVEL_EFFECTS_AND_TESTS.csv',out);return out

if __name__=='__main__':
 rows,summary,common,complete=analyze();stats=statistics_analysis(rows);print(json.dumps(dict(complete=sum(r['run_status']=='COMPLETE_VALID' for r in rows),planned=len(rows),finished_all=complete,primary_complete=sum(r['primary'] and r['status']=='COMPLETE' for r in stats))))
