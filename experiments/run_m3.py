from pathlib import Path
import argparse,json,os,subprocess,time,hashlib
p=argparse.ArgumentParser();p.add_argument("--sequence",required=True);p.add_argument("--dataset",type=Path,required=True);p.add_argument("--association",type=Path,required=True);p.add_argument("--vocabulary",type=Path,required=True);p.add_argument("--weights",type=Path,required=True);p.add_argument("--yolov5",type=Path,required=True);p.add_argument("--output",type=Path,required=True);p.add_argument("--repeat",type=int,default=1);p.add_argument("--arm",choices=["M0","M3"],default="M3");a=p.parse_args()
R=Path(__file__).resolve().parents[1];spec=next(x for x in json.loads((R/"configs/sequences.json").read_text()) if x["sequence"]==a.sequence)
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
assert sha(a.association)==spec["association_sha256"],"Use the frozen association input; different input requires separate reporting."
assert sha(a.weights)=="78558867515e9d9654c52ed87c40c22d90a983bea63450c611cbd8c2b13e3aa2","Model identity mismatch"
a.output.mkdir(parents=True,exist_ok=False);base=a.output.resolve();run_id=a.sequence+"_"+a.arm+"_R"+str(a.repeat);d=base/"RUNS"/run_id;d.mkdir(parents=True)
for q in [base/"LOGS",base/"MODELS/mplcache",base/"MODELS/config"]:q.mkdir(parents=True,exist_ok=True)
(base/"LOGS/ACTIVE_RUN").write_text(run_id)
env=dict(os.environ);env.update(json.loads((R/"configs/frozen_environment.json").read_text()));env.update(M3_RUN_ROOT=str(base),M3_YOLOV5_ROOT=str(a.yolov5.resolve()),M3_WEIGHTS=str(a.weights.resolve()),ORB_SLAM2_OUTPUT_DIR=str(d),IBGPR_PREFLIGHT_MAX_FRAMES=str(spec["frames"]),IBGPR_RUN_ID=run_id,STAGE12_MODE="2" if a.arm=="M3" else "0",STAGE9_DYNAMIC="1" if a.arm=="M3" else "0",LD_LIBRARY_PATH=str(R/"build/lib")+":"+env.get("LD_LIBRARY_PATH",""))
service=None
try:
 if a.arm=="M3":
  log=(base/"LOGS/service.log").open("x");service=subprocess.Popen(["python3","-B",str(R/"semantic/seg_service.py")],env=env,stdout=log,stderr=log)
  for _ in range(1200):
   if (base/"LOGS/SEG_READY.json").exists():break
   if service.poll() is not None:raise RuntimeError("semantic service failed")
   time.sleep(.1)
  else:raise RuntimeError("semantic startup timeout")
 argv=[str(R/"build/bin/rgbd_m3"),str(a.vocabulary.resolve()),str((R/spec["camera"]).resolve()),str(a.dataset.resolve()),str(a.association.resolve())]
 (d/"identity.json").write_text(json.dumps({"run_id":run_id,"sequence":a.sequence,"arm":a.arm,"argv":argv,"repeat":a.repeat,"expected_frames":spec["frames"]},indent=2))
 with (d/"slam.log").open("x") as f:r=subprocess.run(argv,cwd=d,env=env,stdout=f,stderr=f)
 (d/"exit_code.txt").write_text(str(r.returncode));assert r.returncode==0
finally:
 if service:
  (base/"LOGS/SEG_STOP").write_text("finished")
  try:service.wait(timeout=60)
  finally:log.close()
