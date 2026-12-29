# M3: Pixel-Level Semantic Association Filtering for Dynamic RGB-D SLAM

Code accompanying **Dynamic RGB-D SLAM via Pixel-Level Semantic Association Filtering**, prepared for Applied Intelligence. Authors: Jianing Dong and Chunyan Wang. Chinese instructions: [README_ZH.md](README_ZH.md).

## Method and frozen scope

M3 uses YOLOv5s-seg v7.0 current-frame person masks to screen established Frame–MapPoint associations **after native matching and before native pose optimization**. The retained set must satisfy 30 associations, six occupied cells of a 4×4 grid and15 positive-depth associations; otherwise semantic deletion is rolled back. The native ORB/PnP/g2o, tracking, local mapping and loop-closure paths remain those of the frozen project-derived baseline. This baseline is not labelled official ORB-SLAM2.

The repository includes the actual67 translation units and188 source/header prerequisites of the final frozen M3 link graph, not a new implementation on a different SLAM base. `runtime/source/base` is inherited native code; `runtime/source/compat` contains only compile-time compatibility prerequisites selected from the frozen dependency graph. Legacy declarations/ABI needed by that graph remain; disabled extensions are not additional M3 methods. No other paper's experiment directory, manuscript, unpublished results or development backup is included. `SOURCE_IDENTITIES.csv` records every source origin/hash and include-path relocation. Model/inference identities are in `semantic/SOURCE_IDENTITY.json`.

## Layout

- `runtime/`: frozen source closure, compiler/link recipes and source-only builder
- `semantic/`: unchanged inference/mask/IPC operations with configurable paths
- `configs/`: exact camera files, input-list hashes, fixed environment and ablation settings
- `experiments/`: bounded run interface; original MASK/BBOX and threshold source/analysis
- `evaluation/`: frozen rigid-SE(3) and adjacent-input-RPE primitives, with CLI
- `analysis/`: statistical/figure source from the completed studies
- `docs/`: dependencies, provenance, licensing and evidence/data boundaries

## Dependencies and build (Linux/WSL)

Use a C++14 compiler, OpenCV4.2, Eigen3.3, Pangolin with its original component libraries, pthreads and OpenGL/GLEW. Historical experiment hardware was Intel i7-10870H and RTX3060 Laptop GPU. Python semantic inference needs CUDA-enabled PyTorch, torchvision, OpenCV and the dependencies of the **v7.0** YOLOv5 release, with FP32 inference. Analysis uses `requirements.txt`; install into an independent virtual environment.

```bash
python3 runtime/build.py --check --jobs 2  # compiler syntax checks only
python3 runtime/build.py --jobs 2          # builds libraries/driver; does not run SLAM
```

`--prefix` can relocate the external Pangolin installation from `/usr/local`. Do not substitute a different g2o or DBoW2 implementation: their frozen source is included. A rebuilt executable is not claimed byte-identical to the archived binary or guaranteed to reproduce a multithreaded trajectory exactly.

## External inputs

Obtain TUM RGB-D and Bonn RGB-D Dynamic images/depth/GT from their maintainers; obtain the ORB vocabulary from ORB-SLAM2. None is redistributed. Obtain YOLOv5 code at https://github.com/ultralytics/yolov5/tree/v7.0 and its original segmentation weights. The verified frozen weights must hash to:

`78558867515e9d9654c52ed87c40c22d90a983bea63450c611cbd8c2b13e3aa2`

The original v7.0 code ZIP hashes to `a40568a7979c4b27195d198987e49610de86b038b044f2521f5515455571f852`. No weight is downloaded or inference executed merely by cloning/building this repository. The original association lists are input metadata available with the supporting records on reasonable request. `configs/sequences.json` specifies their SHA256 and frame counts:595,694,827,866,1021,580,332 across the seven evaluated sequences. Do not silently replace them with different frame ranges.

## Run and evaluate

```bash
python3 experiments/run_m3.py --sequence 3_walking_xyz \
 --dataset DATA/sequence --association DATA/association.txt \
 --vocabulary DATA/ORBvoc.txt --weights DATA/yolov5s-seg.pt \
 --yolov5 EXTERNAL/yolov5-7.0 --output OUTPUT/new_experiment --repeat 1
python3 evaluation/evaluate.py --run OUTPUT/new_experiment/RUNS/3_walking_xyz_M3_R1 \
 --gt DATA/sequence/groundtruth.txt --output OUTPUT/metrics.json
```

The run wrapper refuses an existing output and mismatched frozen inputs. It launches the original segmentation protocol and the frozen driver, not a replacement optimizer. `--arm M0` disables the semantic screen. The original comparative timing environment could include an idle detection service; account for that qualification before claiming the same GPU-memory or system-cost boundary from the simplified launcher.

## Ablations and comparisons

Build the original diagnostic variant after the main build with `python3 experiments/build_variant.py mask_bbox` or `threshold`. Use `M3_SELECTION_REGION=BBOX|MASK` for the same-prediction experiment and the three `M3_MIN_*` variables in `configs/ablations.json` for the seven prespecified threshold tuples. These are source variants of already completed studies, not new optimal parameters. The original stage controllers under `historical_scripts` expect their original evidence-tree layout and frozen predictions; they are provided with that scope, not as a promise that raw records are bundled. Analysis scripts consume author-supplied frozen CSVs; figure generation does not manufacture missing methods or trajectories.

The completed paper counts435 selected complete runs,431 globally evaluable trajectories, and70 threshold runs as a subset. ORB-SLAM3 has2/5 and4/5 globally evaluable runs for walking_xyz/halfsphere; do not rank these as five-run error cohorts. Raw frame-level samples are not independent runs. Preserve all adverse MASK/BBOX results, nonsignificant support/threshold findings and preprocessing/timing qualifications. Public comparison implementations remain their own independently licensed dependencies, not silently bundled source.

## Release, licence and data

The fixed paper tag is `m3-applied-intelligence-v1.0.0`; the Git commit, `SHA256SUMS` and `SOURCE_IDENTITIES.csv` identify this release. GPLv3 and retained third-party notices apply; see `docs/THIRD_PARTY_NOTICES.md`. No credentials, original experiment logs, datasets, vocabulary or model weights are newly published. Data/supporting records follow the manuscript's actual availability arrangement. No SLAM or optimizer execution was performed while preparing this release.
