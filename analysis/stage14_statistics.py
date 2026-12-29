from pathlib import Path
import csv,json,itertools,math
import numpy as np
O=Path(__file__).resolve().parents[1]
def read(p):return list(csv.DictReader(p.open()))
def save(n,rr):
 if not rr:return
 with(O/n).open('w',newline='')as f:
  w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rr for k in r)));w.writeheader();w.writerows(rr)
rows=read(O/'07_FULL_SEQUENCE_RAW_RESULTS.csv');metrics=['ate_m','rpe_t_m','rpe_r_deg','tracking_rate','gt_coverage','total_mean_ms','total_p95_ms','fps'];rng=np.random.default_rng(1414);summary=[];effects=[]
def vals(rr,k):return np.array([float(r[k])for r in rr if r.get(k) not in ['',None,'NOT_AVAILABLE']and math.isfinite(float(r[k]))])
for seq in sorted(set(r['sequence']for r in rows)):
 groups={a:[r for r in rows if r['sequence']==seq and r['arm']==a]for a in ['M0','M1','M2','M3']}
 for a,rr in groups.items():
  for k in metrics:
   v=vals(rr,k)
   if not len(v):continue
   boot=rng.choice(v,(10000,len(v))).mean(1);lo,hi=np.percentile(boot,[2.5,97.5]);summary.append(dict(sequence=seq,arm=a,metric=k,run_count=len(rr),metric_valid_runs=len(v),mean=v.mean(),sd=np.std(v,ddof=1)if len(v)>1 else'',median=np.median(v),ci95_low=lo,ci95_high=hi,failed_process_runs=sum(r['exit']!='0'for r in rr),scope='independent run, unadjusted bootstrap CI'))
 for ref in ['M0','M1','M2']:
  for k in metrics:
   a,b=vals(groups['M3'],k),vals(groups[ref],k)
   if not len(a)or not len(b):continue
   observed=a.mean()-b.mean();ba=rng.choice(a,(10000,len(a))).mean(1);bb=rng.choice(b,(10000,len(b))).mean(1);lo,hi=np.percentile(ba-bb,[2.5,97.5]);pool=np.r_[a,b];perms=[]
   if len(pool)<=10:
    for comb in itertools.combinations(range(len(pool)),len(a)):
     mask=np.zeros(len(pool),bool);mask[list(comb)]=1;perms.append(pool[mask].mean()-pool[~mask].mean())
    p=float(np.mean(np.abs(perms)>=abs(observed)-1e-12))
   else:p=None
   pooled=np.sqrt(((len(a)-1)*np.var(a,ddof=1)+(len(b)-1)*np.var(b,ddof=1))/(len(a)+len(b)-2))if min(len(a),len(b))>1 else np.nan
   effects.append(dict(sequence=seq,reference=ref,metric=k,n_M3=len(a),n_reference=len(b),M3_mean=a.mean(),reference_mean=b.mean(),delta=observed,delta_ci95_low=lo,delta_ci95_high=hi,relative_change_percent=100*observed/b.mean()if b.mean()!=0 else'',improvement_percent=-100*observed/b.mean()if k in ['ate_m','rpe_t_m','rpe_r_deg']and b.mean()!=0 else'',tracking_change_pp=100*observed if k=='tracking_rate'else'',cohen_d=observed/pooled if pooled>0 else'',permutation_p=p,primary=(ref in ['M0','M2']and k in ['ate_m','tracking_rate','total_mean_ms']),holm_p='',comparison='unpaired run distributions; common frame pairs only descriptive'))
primary=[i for i,r in enumerate(effects)if r['primary']and r['permutation_p']is not None];order=sorted(primary,key=lambda i:effects[i]['permutation_p']);prev=0
for rank,i in enumerate(order):prev=max(prev,min(1,effects[i]['permutation_p']*(len(order)-rank)));effects[i]['holm_p']=prev
save('ANALYSIS/RUN_SUMMARY.csv',summary);save('ANALYSIS/STATISTICAL_EFFECTS.csv',effects);save('12_FINAL_ABLATION_RESULTS.csv',effects)
# Service cost/actual calls are separate overlapping intervals, not summed with frame latency.
service=[]
for kind in ['SEG','DET']:
 p=O/'LOGS'/('FULL_'+kind+'_TIMINGS.csv')
 if not p.exists():continue
 raw=read(p)
 for run in sorted(set(x['run']for x in raw)):
  rr=[x for x in raw if x['run']==run];r=next(x for x in rows if x['run_id']==run)
  ks=['preprocess_ms','infer_ms','nms_ms','mask_restore_ms','write_ms']if kind=='SEG'else['read_preprocess_ms','inference_ms','nms_ms','service_ms']
  for k in ks:
   v=np.array([float(x[k])for x in rr]);service.append(dict(run_id=run,sequence=r['sequence'],arm=r['arm'],component=kind+'_'+k,unit='ms/call',calls=len(v),mean=v.mean(),median=np.median(v),p95=np.percentile(v,95),max=v.max(),scope='nested service wall time; not additive to end-to-end latency'))
for r in rows:
 for k in ['total_mean_ms','total_median_ms','total_p95_ms','tracking_mean_ms','optimization_ms_sum','rss_kib','wall_s','fps']:
  service.append(dict(run_id=r['run_id'],sequence=r['sequence'],arm=r['arm'],component=k,unit='see component suffix',calls=r['frames'],mean=r[k],median='',p95='',max='',scope='native run interval; nested not additive'))
save('10_COMPUTATIONAL_COST_RESULTS.csv',service)
print('STATISTICS',len(rows),'runs',len(effects),'contrasts',len(primary),'primary tests')
