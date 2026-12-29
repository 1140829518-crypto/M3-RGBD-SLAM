"""Freeze the 50-run order before any new MASK/BBOX trajectory exists."""
from pathlib import Path
import csv
import hashlib
import json
import random
import sys

OUT = Path(__file__).resolve().parents[1]
W = OUT.parent
SEQUENCES = ("3_walking_xyz", "3_walking_rpy", "3_walking_halfsphere",
             "rgbd_bonn_person_tracking", "rgbd_bonn_synchronous")


def digest(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1024 * 1024), b""):
            h.update(block)
    return h.hexdigest()


def reference(seq):
    if seq.startswith("3_"):
        root = W / "IBGPR_STAGE14_FINAL_ONLINE_VALIDATION"
        d = root / "RUNS" / ("FULL_" + seq + "_M3_R1")
    else:
        root = W / "IBGPR_STAGE15_M3_FEATURE_DRIVEN_SEMANTIC_REFINEMENT"
        d = root / "RUNS" / ("BONN_" + seq + "_M3_R1")
    data = json.loads((d / "identity.json").read_text())
    args = data["argv"]
    assert digest(args[2]) == data["config_sha"]
    assert digest(args[4]) == data["association_sha"]
    assert data["expected_frames"] > 300
    return data


def main():
    path = OUT / "03_RUN_MANIFEST.csv"
    if path.exists():
        raise RuntimeError("run order is already frozen; refusing to regenerate")
    refs = {seq: reference(seq) for seq in SEQUENCES}
    rng = random.Random(17019)
    plan = []
    for repeat in range(1, 6):
        blocks = list(SEQUENCES)
        rng.shuffle(blocks)
        for seq in blocks:
            arms = ["BBOX", "MASK"]
            rng.shuffle(arms)
            ref = refs[seq]
            for arm in arms:
                plan.append(dict(order=len(plan)+1,
                                 run_id="MVSB_"+seq+"_"+arm+"_R"+str(repeat),
                                 sequence=seq, arm=arm, repeat=repeat,
                                 expected_frames=ref["expected_frames"],
                                 vocabulary_path=ref["argv"][1],
                                 config_path=ref["argv"][2],
                                 input_directory=ref["argv"][3],
                                 association_path=ref["argv"][4],
                                 config_sha256=ref["config_sha"],
                                 association_sha256=ref["association_sha"],
                                 source_seed=31, scheduling_seed=17019,
                                 python_version=sys.version.split()[0],
                                 status="PLANNED_NOT_RUN"))
    assert len(plan) == 50 and len({r["run_id"] for r in plan}) == 50
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(plan[0]))
        writer.writeheader()
        writer.writerows(plan)
    print("FROZEN_RUN_MANIFEST", path, digest(path), len(plan))


if __name__ == "__main__":
    main()
