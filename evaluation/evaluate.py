import argparse,json
from pathlib import Path
import metrics_readonly as f
p=argparse.ArgumentParser();p.add_argument("--run",type=Path,required=True);p.add_argument("--gt",type=Path,required=True);p.add_argument("--output",type=Path,required=True);a=p.parse_args()
f.ROOT=a.run.resolve().parent;f.GT=a.gt.resolve();t,g=f.load_gt();frames,matched=f.load_run(a.run.name,t,g)
assert frames,"No input-frame records"
tracked={r["input_index"] for r in frames if r["tracking_ok"]}
matched={k:v for k,v in matched.items() if k in tracked}
result={"frames":len(frames),"tracking_coverage":sum(x["tracking_ok"] for x in frames)/len(frames),"gt_coverage":len(matched)/len(frames),"errors":f.metrics(matched),"scope":"rigid SE(3), 20ms GT matching, adjacent-input RPE; no scale or gap stitching"}
a.output.write_text(json.dumps(result,indent=2));print(json.dumps(result))
