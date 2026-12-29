"""Evaluate bounded diagnostic trajectories against the same TUM ground truth."""
import argparse
import bisect
import collections
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parent
GT = ROOT.parent / "ibgpr_multiscene_causal_performance_20261130_01/INPUT/walking_rpy/groundtruth.txt"
NAMES = ("STRICT_M09_OFF_walking_rpy_300", "STRICT_M09_ON_walking_rpy_300")


def load_gt():
    stamps, poses = [], []
    for line in GT.read_text().splitlines():
        if not line or line.startswith("#"):
            continue
        values = [float(x) for x in line.split()]
        if len(values) != 8 or not np.all(np.isfinite(values)):
            raise ValueError("invalid ground truth")
        pose = np.eye(4)
        pose[:3, :3] = Rotation.from_quat(values[4:8]).as_matrix()
        pose[:3, 3] = values[1:4]
        stamps.append(values[0])
        poses.append(pose)
    return stamps, poses


def load_run(name, stamps, gt_poses):
    root = ROOT / name
    frames = [json.loads(line) for line in (root / "frames.jsonl").read_text().splitlines()]
    matched, lines = {}, []
    previous_gt = -1
    for row in frames:
        if not row["pose_available"]:
            continue
        tcw = np.asarray(row["returned_pose"], dtype=np.float64).reshape(4, 4)
        if tcw.shape != (4, 4) or not np.all(np.isfinite(tcw)):
            raise ValueError("bad estimate")
        twc = np.linalg.inv(tcw)
        q = Rotation.from_matrix(twc[:3, :3]).as_quat()
        lines.append("{:.9f} {:.9f} {:.9f} {:.9f} {:.12f} {:.12f} {:.12f} {:.12f}".format(
            row["timestamp"], *twc[:3, 3], *q))
        index = bisect.bisect_left(stamps, row["timestamp"])
        choices = [j for j in (index - 1, index) if 0 <= j < len(stamps)]
        nearest = min(choices, key=lambda j: abs(stamps[j] - row["timestamp"]))
        if abs(stamps[nearest] - row["timestamp"]) >= 0.02 or nearest <= previous_gt:
            continue
        previous_gt = nearest
        matched[row["input_index"]] = (twc, gt_poses[nearest], row["timestamp"])
    return frames, matched


def metrics(matched):
    keys = sorted(matched)
    if len(keys) < 3:
        raise ValueError("fewer than three aligned poses")
    est = np.asarray([matched[i][0][:3, 3] for i in keys])
    gt = np.asarray([matched[i][1][:3, 3] for i in keys])
    est_center, gt_center = est.mean(axis=0), gt.mean(axis=0)
    u, singular, vt = np.linalg.svd((est - est_center).T @ (gt - gt_center))
    matrix = np.eye(3)
    matrix[-1, -1] = np.linalg.det(vt.T @ u.T)
    align = vt.T @ matrix @ u.T
    fitted = (align @ (est - est_center).T).T + gt_center
    ate = np.linalg.norm(fitted - gt, axis=1)
    trans, rot = [], []
    for i, j in zip(keys[:-1], keys[1:]):
        if j != i + 1:
            continue
        est_relative = np.linalg.inv(matched[i][0]) @ matched[j][0]
        gt_relative = np.linalg.inv(matched[i][1]) @ matched[j][1]
        error = np.linalg.inv(gt_relative) @ est_relative
        trans.append(np.linalg.norm(error[:3, 3]))
        rot.append(np.degrees(Rotation.from_matrix(error[:3, :3]).magnitude()))
    def summary(values):
        arr = np.asarray(values)
        if len(arr)==0:return {"count":0,"rmse":None,"mean":None,"median":None,"p95":None}
        return {"count": int(len(arr)), "rmse": float(np.sqrt(np.mean(arr ** 2))),
                "mean": float(np.mean(arr)), "median": float(np.median(arr)),
                "p95": float(np.percentile(arr, 95))}
    return {"gt_matches": len(keys), "ate_m": summary(ate),
            "rpe_translation_m": summary(trans), "rpe_rotation_deg": summary(rot),
            "alignment": "SE3 rotation and translation, no scale",
            "rpe_pair_rule": "only consecutive input indices with valid poses and GT"}


def diagnostics(name):
    rows = [json.loads(line) for line in (ROOT / name / "invocations.jsonl").read_text().splitlines()]
    rounds = [round_item for row in rows for round_item in row.get("rounds", [])]
    candidates = [factor for round_item in rounds for factor in round_item.get("candidates", [])]
    return {
        "invocations": len(rows),
        "status_counts": dict(collections.Counter(row["status"] for row in rows)),
        "original_level1_sum_across_invocations": sum(row.get("original_level1", 0) for row in rows),
        "candidate_evaluations_across_rounds": len(candidates),
        "geometry_eligible_across_rounds": sum(round_item.get("eligible", 0) for round_item in rounds),
        "selected_edges_across_rounds": sum(round_item.get("recovered", 0) for round_item in rounds),
        "native_candidate_error_calls": sum(factor.get("solve_errors", 0) for factor in candidates),
        "native_candidate_jacobian_calls": sum(factor.get("solve_jacobians", 0) for factor in candidates),
        "commits": sum(row.get("on_commits", 0) for row in rows),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repeat", type=int, choices=(1, 2), default=1)
    args = parser.parse_args()
    names = tuple(name + ("_R2" if args.repeat == 2 else "") for name in NAMES)
    stamps, gt = load_gt()
    runs = {}
    for name in names:
        frames, matched = load_run(name, stamps, gt)
        times = np.asarray([row["track_ns"] / 1e6 for row in frames])
        runs[name] = {"frames": len(frames), "tracking_ok": sum(row["tracking_ok"] for row in frames),
                      "pose_available": sum(row["pose_available"] for row in frames),
                      "tracking_ms": {"mean": float(times.mean()), "median": float(np.median(times)),
                                      "p95": float(np.percentile(times, 95))},
                      "all_available": metrics(matched), "diagnostics": diagnostics(name),
                      "_matched": matched}
    common = set(runs[names[0]]["_matched"]) & set(runs[names[1]]["_matched"])
    for name in names:
        runs[name]["common_frames"] = metrics({i: runs[name]["_matched"][i] for i in common})
        del runs[name]["_matched"]
    result = {"groundtruth": str(GT), "timestamp_tolerance_s": 0.02,
              "common_input_indices": len(common), "runs": runs,
              "interpretation": "single paired diagnostic; 0 recovery commits cannot support an S benefit claim"}
    with (ROOT / ("COMPARISON_METRICS_R2.json" if args.repeat == 2 else "COMPARISON_METRICS.json")).open("x") as output:
        json.dump(result, output, indent=2, ensure_ascii=False, allow_nan=False)
        output.write("\n")
    print(json.dumps(result, ensure_ascii=False))


if __name__ == "__main__":
    main()
