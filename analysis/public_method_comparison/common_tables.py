from pathlib import Path
import csv,json,pickle,importlib.util,hashlib,shutil
import numpy as np
O=Path(__import__('os').environ['M3_ORB3_EVIDENCE_ROOT']);W=O.parent;P=Path(__import__('os').environ['M3_COMPARISON_TABLE_ROOT'])
rd=lambda p:list(csv.DictReader(Path(p).open()))
def wr(p,rr):
 with Path(p).open('w',newline='') as f:w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rr for k in r)));w.writeheader();w.writerows(rr)
spec=importlib.util.spec_from_file_location('metric',W/'IBGPR_STAGE14_FINAL_ONLINE_VALIDATION/CODE/metrics_readonly.py');m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
cache=pickle.load((O/'EVIDENCE/ANALYSIS_CACHE.pkl').open('rb'));old=rd(P/'PUBLIC_RUN_LEVEL_UNIFIED_METRICS.csv');rows=[dict(x,evidence_batch='PRESERVED_PRIOR_NON_ORB3_COMMON_SUPPORT') for x in rd(P/'PUBLIC_06_COMMON_FRAME_COMPARISON.csv') if x['comparison_method'] not in ['ORB_SLAM3','ORB-SLAM3']]
new=[]
for seq in json.loads((O/'EVIDENCE/INPUTS.json').read_text()):
 other=sorted([(rid,z) for rid,z in cache.items() if z['seq']==seq],key=lambda a:a[1]['rep']);assert len(other)==5
 if not all(x['fullvalid'] for rid,x in other):
  for metric in ['ate_m','rpe_t_m','rpe_r_deg']:new.append(dict(sequence=seq,comparison_method='ORB_SLAM3',common_input_frames='',metric=metric,m3_n=0,other_n=0,m3_mean='',m3_sample_sd='',other_mean='',other_sample_sd='',source_run_ids=';'.join(rid for rid,z in other),rule='FULL_FIVE_GLOBAL_COMMON_SUPPORT_BLOCKED; see COMMON_FRAME_COMPARISON.csv for individually labelled global/map-stage supports',evidence_batch='NEW_ORB3_MAP_V1',status='COMPLETE_EVALUATION_BLOCKED'))
  continue
 zs=[];runids=[]
 for rid,a in other:
  rr=next(x for x in old if x['method']=='M3' and x['sequence']==seq and x['run_id'].endswith('_R'+str(a['rep'])));d=Path(rr['run_directory']);i=json.loads((d/'identity.json').read_text());m.ROOT=d.parent;m.GT=Path(i['argv'][3])/'groundtruth.txt';t,g=m.load_gt();f,z=m.load_run(d.name,t,g);z={k:v for k,v in z.items() if f[k]['tracking_ok']};zs.append(z);runids.append(rr['run_id'])
 inter=set.intersection(*(set(z) for z in zs+[z['z'] for rid,z in other]));assert inter
 data=[]
 for z in zs+[z['z'] for rid,z in other]:data.append(m.metrics({k:z[k] for k in inter}))
 for key,mkey in [('ate_m','ate_m'),('rpe_t_m','rpe_translation_m'),('rpe_r_deg','rpe_rotation_deg')]:
  aa=[x[mkey]['rmse'] for x in data[:5]];bb=[x[mkey]['rmse'] for x in data[5:]]
  new.append(dict(sequence=seq,comparison_method='ORB_SLAM3',common_input_frames=len(inter),metric=key,m3_n=5,other_n=5,m3_mean=float(np.mean(aa)),m3_sample_sd=float(np.std(aa,ddof=1)),other_mean=float(np.mean(bb)),other_sample_sd=float(np.std(bb,ddof=1)),source_run_ids=';'.join(runids+[rid for rid,z in other]),rule='intersection of all ten complete run GT-matched input indices; independent SE3 alignment per run; RPE adjacent input indices only',evidence_batch='NEW_ORB3_MAP_V1',status='COMPLETE_VALID'))
 wr(O/'EVIDENCE'/('ORB3_M3_FIXED_TEN_RUN_COMMON_INDICES_'+seq+'.csv'),[dict(input_index=k) for k in sorted(inter)])
# DynaPix retains its already-qualified descriptive common support, never called fully fair.
dy=rd(P/'DYNAPIX_DYNAPIX_M3_HALFSPHERE_COMMON_FRAMES.csv')
for key,mkey in [('ate_m','ate_m'),('rpe_t_m','rpe_translation_m'),('rpe_r_deg','rpe_rotation_deg')]:
 aa=[float(x[mkey]) for x in dy if x['method']=='M3'];bb=[float(x[mkey]) for x in dy if x['method']=='DynaPix'];assert len(aa)==len(bb)==5
 rows.append(dict(sequence='3_walking_halfsphere',comparison_method='DynaPix',common_input_frames=dy[0]['common_input_frames'],metric=key,m3_n=5,other_n=5,m3_mean=float(np.mean(aa)),m3_sample_sd=float(np.std(aa,ddof=1)),other_mean=float(np.mean(bb)),other_sample_sd=float(np.std(bb,ddof=1)),source_run_ids=';'.join(x['run_id'] for x in dy),rule='preserved native halfsphere ten-run common support; official precomputed motion probabilities; DESCRIPTIVE_ONLY',evidence_batch='PRESERVED_DYNAPIX_HALFSPHERE',status='DESCRIPTIVE_ONLY'))
wr(O/'COMMON_FRAME_SEVEN_METHOD_COMPARISON.csv',rows+new)
wr(O/'COMMON_FRAME_ORB3_M3_FIXED_SUPPORT.csv',new)
shutil.copy2('/tmp/orb3_common_tables.py',O/'CODE/common_tables.py')
print('COMMON_FIXED_SUPPORT_READY',len(rows+new),'rows',sum(x.get('status')=='COMPLETE_VALID' for x in new),'ORB3 valid metric cells')
