from pathlib import Path
import argparse,json,subprocess
p=argparse.ArgumentParser();p.add_argument("variant",choices=["mask_bbox","threshold"]);a=p.parse_args();R=Path(__file__).resolve().parents[1];B=R/("build_"+a.variant);(B/"obj").mkdir(parents=True,exist_ok=True);(B/"lib").mkdir(exist_ok=True)
j=json.loads((R/"runtime/build_recipe.json").read_text());s=R/"experiments"/a.variant/"frozen_source";replacements={}
for u in j["units"]:
 name=Path(u["source"]).name
 q=s/("Tracking.cc" if "Tracking" in name else "Optimizer.cc")
 if u["group"]!="core" or not any(x in name for x in ["Tracking","Optimizer"]) or not q.exists():continue
 cmd=[x.replace("@REPO@",str(R)).replace("@BUILD@",str(R/"build")) for x in u["command"]];cmd[cmd.index("-c")+1]=str(q);cmd[cmd.index("-o")+1]=str(B/"obj"/(u["name"]+".o"));cmd.insert(1,"-iquote"+str(s));subprocess.run(cmd,check=True);replacements[str(R/"build/obj"/(u["name"]+".o"))]=str(B/"obj"/(u["name"]+".o"))
cmd=[x.replace("@REPO@",str(R)).replace("@BUILD@",str(R/"build")) for x in j["core_link"]];cmd=[replacements.get(x,x) for x in cmd];cmd[cmd.index("-o")+1]=str(B/"lib/libORB_SLAM2.so");subprocess.run(cmd,check=True)
print("Variant library built only; no SLAM or solver was executed.")
