from pathlib import Path
import csv,json,collections
import numpy as np
O=Path(__import__('os').environ['M3_ORB3_EVIDENCE_ROOT']);P=Path(__import__('os').environ['M3_COMPARISON_TABLE_ROOT'])
def rd(p):return list(csv.DictReader(Path(p).open()))
def wr(p,r):
 if r:
  with Path(p).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for x in r for k in x)));w.writeheader();w.writerows(r)
old=[r for r in rd(P/'PUBLIC_RUN_LEVEL_UNIFIED_METRICS.csv') if r['method']!='ORB_SLAM3'];new=rd(O/'05_ORBSLAM3_FULL_RUN_RESULTS.csv');inputs=json.loads((O/'EVIDENCE/INPUTS.json').read_text());seqs=list(inputs);methods=['M0','ORB_SLAM2','ORB_SLAM3','DynaSLAM_G','DynaSLAM_NG','DynaPix','M3']
rows=old[:]
for r in new:
 identity=json.loads((Path(r['run_directory'])/'identity.json').read_text())
 rows.append(dict(r,method='ORB_SLAM3',gt_matched_frames=r['GT_valid_online_frames'],config_sha=identity['config_sha'],association_sha=identity['association_sha']))
for r in rd(P/'DYNAPIX_DYNAPIX_M3_HALFSPHERE_RUN_METRICS.csv'):
 if r['method']=='DynaPix':rows.append(dict(r,rpe_t_m=r['rpe_translation_m'],rpe_r_deg=r['rpe_rotation_deg'],gt_matched_frames=r['gt_matches'],rss_kib=r['peak_rss_kib'],timing_scope='SLAM_ONLY_OFFICIAL_PRECOMPUTED_MOTION_PROBABILITY_GT_PROVENANCE_LIMIT',total_frame_mean_ms='NOT_AVAILABLE',total_frame_p95_ms='NOT_AVAILABLE'))
wr(O/'SEVEN_METHOD_RUN_LEVEL_RESULTS.csv',rows)
metrics=['ate_m','rpe_t_m','rpe_r_deg','tracking_rate','gt_coverage','track_mean_ms','track_p95_ms','total_frame_mean_ms','total_frame_p95_ms','process_fps','rss_kib'];table=[]
for seq in seqs:
 for meth in methods:
  r=[x for x in rows if x['sequence']==seq and x['method']==meth]
  for metric in metrics:
   vals=[]
   for x in r:
    try:v=float(x.get(metric,''))
    except (ValueError,TypeError):continue
    if np.isfinite(v):vals.append(v)
   scope='FULL_ONLINE' if r else 'NOT_RUN_IN_THIS_COMPARISON'
   rank=len(vals)==5 and metric in ['ate_m','rpe_t_m','rpe_r_deg','tracking_rate','gt_coverage']
   if meth=='DynaPix':scope='DESCRIPTIVE_ONLY_OFFLINE_PROBABILITY';rank=False
   if meth in ['DynaSLAM_G','DynaSLAM_NG']:scope='DISCLOSED_COMPATIBLE_PORT_ACCURACY_QUALIFIED_TIMING_DISTINCT'
   if meth=='ORB_SLAM3':
    g=sum(x['status']=='COMPLETE_VALID' for x in r)
    if metric in ['ate_m','rpe_t_m','rpe_r_deg']:scope='FULL_ONLINE_GLOBAL_5' if g==5 else 'GLOBAL_EVALUATION_BLOCKED_OR_PARTIAL_'+str(g)+'_OF_'+str(len(r));rank=g==5
   table.append(dict(sequence=seq,method=meth,metric=metric,complete_run_count=len(r),metric_valid_runs=len(vals),mean=float(np.mean(vals)) if vals else '',sample_sd=float(np.std(vals,ddof=1)) if len(vals)>1 else '',scope=scope,fair_five_run_global_rank=rank,mean_interpretation='Descriptive; smaller cohort/global-map restrictions must not be hidden',missing='NO_RECORD' if not r else ('FIELD_NOT_RECORDED' if not vals else '')))
wr(O/'SEVEN_METHOD_LONG_SUMMARY.csv',table)
for file,key in [('ATE_COMPARISON.csv','ate_m'),('RPE_TRANSLATION_COMPARISON.csv','rpe_t_m'),('RPE_ROTATION_COMPARISON.csv','rpe_r_deg'),('TRACKING_COMPARISON.csv','tracking_rate')]:wr(O/file,[x for x in table if x['metric']==key])
wr(O/'COMPUTATIONAL_COST_COMPARISON.csv',[x for x in table if x['metric'] in metrics[5:]])
header='| Sequence | '+' | '.join(methods)+' |\n|---|'+'---:|'*len(methods)+'\n'
text='# Seven-sequence / seven-method updated comparison\n\nMean ± sample SD, metres / degrees / coverage fraction as stated. Global ATE/RPE cells require five verified full online coordinate trajectories. EVALUATION_BLOCKED is retained rather than replacing with individually GT-fitted maps. DynaPix is the existing halfsphere-only offline-probability descriptive comparison. No literature values are introduced.\n\n'
for metric in metrics[:5]:
 text+='## '+metric+'\n\n'+header
 for seq in seqs:
  vals=[]
  for meth in methods:
   x=next(x for x in table if x['sequence']==seq and x['method']==meth and x['metric']==metric)
   v='NOT_RUN' if x['complete_run_count']==0 else 'NOT_AVAILABLE'
   if x['metric_valid_runs']:
    v=f"{x['mean']:.5f} ± {x['sample_sd']:.5f}" if x['sample_sd']!='' else f"{x['mean']:.5f} (n={x['metric_valid_runs']})"
    if meth=='ORB_SLAM3' and metric in ['ate_m','rpe_t_m','rpe_r_deg'] and not x['fair_five_run_global_rank']:v='EVALUATION_BLOCKED / partial n='+str(x['metric_valid_runs'])
    if meth=='DynaPix':v+=' †'
   vals.append(v)
  text+='| '+seq+' | '+' | '.join(vals)+' |\n'
 text+='\n'
(O/'08_FINAL_SEVEN_METHOD_COMPARISON_TABLES.md').write_text(text)
summary=rd(O/'06_ORBSLAM3_SEVEN_SEQUENCE_SUMMARY.csv');wins={k:[] for k in ['ate_m','rpe_t_m','rpe_r_deg']};loss={k:[] for k in wins};detail=[]
for seq in seqs:
 for key in wins:
  a=next(x for x in table if x['sequence']==seq and x['method']=='M3' and x['metric']==key);b=next(x for x in table if x['sequence']==seq and x['method']=='ORB_SLAM3' and x['metric']==key)
  eligible=b['fair_five_run_global_rank'] and b['metric_valid_runs']==5
  reduction=(b['mean']-a['mean'])/b['mean']*100 if eligible else ''
  if eligible:(wins if a['mean']<b['mean'] else loss)[key].append(seq)
  detail.append(dict(sequence=seq,metric=key,eligible_global_5=eligible,M3_mean=a['mean'],ORB3_mean=b['mean'],M3_relative_reduction_percent=reduction,ORB3_n=b['metric_valid_runs']))
wr(O/'M3_ORBSLAM3_EFFECTS.csv',detail)
(O/'EVIDENCE/COMPARISON_COUNTS.json').write_text(json.dumps({'M3_lower_mean':wins,'ORB3_lower_or_equal_mean':loss,'distinct_new_complete_runs':len([r for r in new if r['batch']=='NEW_MAP_V1']),'reused_complete_runs':len([r for r in new if r['batch']=='REUSED_STAGE6_SINGLE_MAP']),'global_valid':sum(r['status']=='COMPLETE_VALID' for r in new),'global_blocked':sum(r['status']!='COMPLETE_VALID' for r in new)},indent=2))
print('COMPARISON_UPDATED',len(new),'ORB3 runs')
