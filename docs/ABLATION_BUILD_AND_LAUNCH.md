# Frozen ablations: build, service contract and library selection

This is a documentation correction for `m3-applied-intelligence-v1.0.1`. The tag,
native method, recorded experiments and launcher sources are unchanged. Commands
below describe reproduction; they were **not executed as new experiments** in
this documentation update. Use an independent output directory and the frozen
input/model identities. No new threshold tuning is implied.

## 1. Build the actual variant

After installing the README dependencies, build the base prerequisites once:

```bash
python3 runtime/build.py --jobs 2
python3 experiments/build_variant.py mask_bbox
python3 experiments/build_variant.py threshold
```

The variant builder reuses the base objects and replaces the frozen Tracking
(and, for mask/bbox, Optimizer) objects. Outputs are
`build_mask_bbox/lib/libORB_SLAM2.so` and
`build_threshold/lib/libORB_SLAM2.so`. Both retain the `libORB_SLAM2.so` SONAME.
`build/bin/rgbd_m3` is the unchanged driver and can load either library.

**Do not use `experiments/run_m3.py` for these ablations.** It prepends
`build/lib` to `LD_LIBRARY_PATH` and starts the base semantic service. Merely
setting `M3_SELECTION_REGION` or `M3_MIN_*` does not select a source variant.
Run the existing native driver directly with the variant directory FIRST, then
the base dependency directory. Do not replace the frozen main library, use
`LD_PRELOAD`, or overwrite a fixed tag.

```bash
export R="$(pwd -P)"                 # repository root
export VARIANT=mask_bbox             # or threshold
export LD_LIBRARY_PATH="$R/build_$VARIANT/lib:$R/build/lib:/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
readelf -d "$R/build_$VARIANT/lib/libORB_SLAM2.so"   # inspect SONAME
readelf -d "$R/build/bin/rgbd_m3"                   # inspect NEEDED
/lib64/ld-linux-x86-64.so.2 --list "$R/build/bin/rgbd_m3"
```

The loader's `--list` does not run SLAM. Its resolved `libORB_SLAM2.so` MUST be
under `build_$VARIANT/lib`; otherwise stop. Save that output and SHA256 of the
driver, variant library, base dependency libraries and camera/association/model.
The paths assume the documented Linux x86-64 environment. A different loader
location must be verified for the host rather than guessed.

## 2. Prepare one fresh run context and the frozen environment

Set absolute, verified paths. Do not copy image datasets or model weights for
repeats. `configs/sequences.json` gives exact sequence names, frame counts,
camera paths and association SHA256; do not substitute all raw camera exposures.
`configs/ablations.json` contains the seven authorized tuples.

```bash
export RUN_ROOT=/absolute/new-output/root
export SEQUENCE=3_walking_rpy
export RUN_ID=REPRO_3_walking_rpy_M3_MASK_R1
export DATASET=/absolute/existing/rgbd-sequence
export ASSOCIATION=/absolute/existing/frozen-association.txt
export VOCABULARY=/absolute/existing/ORBvoc.txt
export YOLOV5=/absolute/existing/yolov5-7.0
export WEIGHTS=/absolute/existing/yolov5s-seg.pt
# RUN_ROOT must not already exist. These are output scaffolding, not source edits.
mkdir "$RUN_ROOT"
mkdir -p "$RUN_ROOT/LOGS" "$RUN_ROOT/MODELS/mplcache" "$RUN_ROOT/MODELS/config" "$RUN_ROOT/RUNS/$RUN_ID"
printf '%s' "$RUN_ID" > "$RUN_ROOT/LOGS/ACTIVE_RUN"
python3 - "$R" "$RUN_ROOT" "$SEQUENCE" "$ASSOCIATION" "$WEIGHTS" <<'PY_ENV'
import sys,json,hashlib,shlex
from pathlib import Path
r,o=map(Path,sys.argv[1:3]);seq,assoc,weight=sys.argv[3:]
spec=next(x for x in json.loads((r/'configs/sequences.json').read_text()) if x['sequence']==seq)
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
assert sha(assoc)==spec['association_sha256']
assert sha(weight)=='78558867515e9d9654c52ed87c40c22d90a983bea63450c611cbd8c2b13e3aa2'
env=json.loads((r/'configs/frozen_environment.json').read_text())
env.update(IBGPR_PREFLIGHT_MAX_FRAMES=str(spec['frames']),STAGE12_MODE='2',STAGE9_DYNAMIC='1')
(o/'frozen.env').write_text(''.join('export '+k+'='+shlex.quote(str(v))+'\n' for k,v in env.items()))
(o/'camera_path.txt').write_text(str((r/spec['camera']).resolve()))
PY_ENV
. "$RUN_ROOT/frozen.env"
export M3_RUN_ROOT="$RUN_ROOT" M3_YOLOV5_ROOT="$YOLOV5" M3_WEIGHTS="$WEIGHTS"
export ORB_SLAM2_OUTPUT_DIR="$RUN_ROOT/RUNS/$RUN_ID" IBGPR_RUN_ID="$RUN_ID"
```

Record the environment and preserve the seed contract in the frozen JSON. Five
runs are independent processes, not guaranteed identical multithreaded maps.
Do not relabel a new run as an archived paper run.

## 3. MASK/BBOX requires the ORIGINAL dual-output semantic service

`experiments/mask_bbox/frozen_source/Stage12.h` mode2 requires BOTH
`seg_i.mask.png` (P5 content) and `seg_i.bbox.pgm` from the same prediction,
plus the frame/timestamp-matched `.response`. It queries only the selected
region. The base `semantic/seg_service.py` DOES NOT write `.bbox.pgm` and is
therefore not a substitute. Keep `FULL_seg_service.py` unmodified.

The frozen original service derives its paths from `__file__`. Satisfy that
existing layout with an external copy/symlinks, without patching the service:

```bash
mkdir -p "$RUN_ROOT/CODE"
cp "$R/experiments/mask_bbox/frozen_source/FULL_seg_service.py" "$RUN_ROOT/CODE/FULL_seg_service.py"
export MODEL_CONTEXT="$(dirname "$RUN_ROOT")/IBGPR_STAGE11_PIXEL_MASK_AND_DIFFERENTIAL_MAPPING_20261216/MODELS"
# This shared context must be fresh or already verified; never overwrite another study.
mkdir -p "$MODEL_CONTEXT/deps"
# If these links already exist, verify their realpath and SHA instead of replacing them.
ln -s "$YOLOV5" "$MODEL_CONTEXT/yolov5-7.0"
ln -s "$WEIGHTS" "$MODEL_CONTEXT/yolov5s-seg-retry.pt"
export M3_VALIDATION_PHASE=FULL M3_SELECTION_REGION=MASK  # BBOX for other arm
python3 "$RUN_ROOT/CODE/FULL_seg_service.py" > "$RUN_ROOT/LOGS/semantic.log" 2>&1 &
export SEG_PID=$!
```

Wait for `LOGS/FULL_SEG_READY.json`, and stop if the service exits or its weight
hash/FP32/input geometry differs. `MODEL_CONTEXT/deps` is only the original
optional dependency search path; install the actual pinned Python dependencies
in the environment. Keep confidence .25, NMS .45, person class0, mask .5 and the
original no-padding 640x480 transformation. Do not construct boxes from mask
extents: the original service writes rounded post-NMS half-open rectangles.
Use identical archived paired probability-free predictions when provided;
otherwise record and compare image/mask/box hashes across arms and do not claim
byte-equivalent predictions without evidence.

## 4. Threshold variant uses the base semantic service

For `VARIANT=threshold`, do NOT start the dual-output service in Sect.3. Use:

```bash
export M3_MIN_ASSOCIATIONS=30 M3_MIN_CELLS=6 M3_MIN_DEPTH=15
export M3_THRESHOLD_DIAGNOSTICS=1
python3 "$R/semantic/seg_service.py" > "$RUN_ROOT/LOGS/semantic.log" 2>&1 &
export SEG_PID=$!
```

Wait for `LOGS/SEG_READY.json`. Keep an `_M3_` component in RUN_ID to retain the
base service's compact-delivery branch. Authorized tuples are only C0=30/6/15,
C1=20/6/15,C2=40/6/15,C3=30/4/15,C4=30/8/15,C5=30/6/10,C6=30/6/20.
The grid remains4x4. This is reproduction, not selection of a new best setting.
For mask/bbox, these threshold variables do not change its fixed30/6/15 code.

## 5. Run the unchanged native driver, preserve exit and service records

In the SAME shell/context after readiness and library checks:

```bash
export LD_LIBRARY_PATH="$R/build_$VARIANT/lib:$R/build/lib:/usr/local/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
CAMERA="$(cat "$RUN_ROOT/camera_path.txt")"
cd "$ORB_SLAM2_OUTPUT_DIR"
"$R/build/bin/rgbd_m3" "$VOCABULARY" "$CAMERA" "$DATASET" "$ASSOCIATION" > slam.log 2>&1
SLAM_EXIT=$?
printf '%s\n' "$SLAM_EXIT" > exit_code.txt
if [ "$VARIANT" = mask_bbox ]; then
  printf 'finished' > "$RUN_ROOT/LOGS/FULL_SEG_STOP"
else
  printf 'finished' > "$RUN_ROOT/LOGS/SEG_STOP"
fi
wait "$SEG_PID"
```

Preserve failures and partial runs; do not retry for a better trajectory.
This direct driver invocation does not create the wrapper's `identity.json`:
record actual argv, environment, dependency hashes, process exit, run/sequence
identity and input frame count as a sidecar. Do not invent metadata or assume
`evaluation/evaluate.py` can consume missing wrapper fields. Frozen historical
controllers/analysis expect their original evidence-tree layout and original
records; those records are available on reasonable request. Direct-run outputs
need their documented identity schema before using a wrapper-dependent evaluator.

Runtime library identity is an execution-evidence obligation. Save loader
`--list` before a permitted run and, if available, the actual process map during
that run; do not infer library identity from the environment variable alone.
No measurement in this guide is a new SLAM result or a claim that a clean-host
end-to-end reproduction was executed during the publication correction.

## 中文要点

先构建原始依赖，再用已有build_variant.py生成独立库；不能用run_m3.py
启动消融，因为它优先base库并启动只输出mask的基础服务。直接调用现有
原生驱动，变体库目录放在LD_LIBRARY_PATH最前，先用动态加载器--list核查。
MASK/BBOX必须采用原始双输出服务及其原有目录布局，不能用基础服务缺失的
bbox输入凑结果；阈值变体采用基础服务和七个固定配置。源码、冻结Tag和
论文实验都不改变。本说明未执行新的SLAM、求解、分割推理或阈值搜索。
