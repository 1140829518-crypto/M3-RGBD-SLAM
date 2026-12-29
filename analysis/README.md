# Original completed-study analysis and figure code

These are the original computations, with private evidence roots replaced by required environment variables. They do not run SLAM. They require supporting records supplied on reasonable request; this release does not invent or publish raw run records. Run in a copy of the appropriate evidence tree because outputs are written beside that tree. Numerical operations are retained; path configuration is not a reanalysis of the paper.

- stage14: original M0/M1/M2/M3 summaries and figures; put the original CODE and RUNS layout together, with evaluation/metrics_readonly.py on PYTHONPATH.
- experiments/mask_bbox: original same-prediction MASK/BBOX comparisons, Welch/Holm analysis and figures. Use the original stage layout and input CSVs.
- experiments/threshold/historical_scripts: original 70-run C0–C6 analysis with 24 exact permutation/Holm comparisons. Retain the recorded input/identity CSVs and failure records.
- publication_figures: actual final figure generators. M3_FIGURE_EVIDENCE_ROOT points to the submitted figure evidence tree containing 07_FINAL_FIGURES/TRAJECTORY_COMPARISONS and its archived aligned INPUT_CSV. The scripts' own surrounding directory supplies 07_FIGURES output and table inputs. No interpolation or new alignment is introduced by the path edits.
- public_method_comparison: actual comparison/aggregate utilities. M3_ORB3_EVIDENCE_ROOT points to the verified ORB-SLAM3 completion evidence tree; M3_COMPARISON_TABLE_ROOT points to the final table directory. M3_EVIDENCE_ROOT identifies the original study parent when needed. No external implementation is bundled here.

Where legacy controllers contain @M3_EVIDENCE_ROOT@ placeholders, configure the original evidence-layout copy before execution. They are historical provenance sources, not the portable primary launcher. The portable primary entry points are experiments/run_m3.py and evaluation/evaluate.py. See SOURCE_IDENTITIES.csv and ANALYSIS_SOURCE_IDENTITIES.csv for released-versus-frozen identities.
