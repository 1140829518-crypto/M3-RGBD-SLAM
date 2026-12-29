from pathlib import Path
import json,subprocess,argparse,concurrent.futures
p=argparse.ArgumentParser();p.add_argument("--check",action="store_true");p.add_argument("--jobs",type=int,default=2);p.add_argument("--prefix",default="/usr/local");a=p.parse_args()
R=Path(__file__).resolve().parents[1];B=R/"build";j=json.loads((R/"runtime/build_recipe.json").read_text())
for d in [B/"obj",B/"lib",B/"bin"]:d.mkdir(parents=True,exist_ok=True)
def exp(cmd):return [x.replace("@REPO@",str(R)).replace("@BUILD@",str(B)).replace("/usr/local",a.prefix) for x in cmd]
def unit(u):
 c=exp(u["command"])
 if a.check:
  k=c.index("-o");del c[k:k+2];c.remove("-c");c.append("-fsyntax-only")
 subprocess.run(c,check=True);print("CHECKED" if a.check else "COMPILED",u["name"],flush=True)
with concurrent.futures.ThreadPoolExecutor(max_workers=a.jobs) as ex:list(ex.map(unit,j["units"]))
if not a.check:
 for group,names in j["dependency_groups"].items():
  libs=subprocess.check_output(["pkg-config","--libs","opencv4"],text=True).split() if group=="DBoW2" else []
  subprocess.run(["c++","-shared","-o",str(B/"lib"/("lib"+group+".so"))]+[str(B/"obj"/(n+".o")) for n in names]+libs,check=True)
 subprocess.run(exp(j["core_link"]),check=True);subprocess.run(exp(j["driver_link"]),check=True)
print("Static compiler checks only; no solver or SLAM execution." if a.check else "Build complete. No solver or SLAM execution was performed.")
