"""Frozen Stage14 SE(3) metrics and preregistered run-level tests."""
from pathlib import Path
import csv
import itertools
import json
import math
import sys

import numpy as np
from scipy.spatial.transform import Rotation
from scipy import stats

O = Path(__file__).resolve().parents[1]
W = O.parent
REPLACED = 'MVSB_3_walking_halfsphere_MASK_R3'
REPLACEMENT = REPLACED + '_INFRA_REPLACEMENT'
def effective_id(run_id):
    return REPLACEMENT if run_id == REPLACED else run_id
S14 = W / 'IBGPR_STAGE14_FINAL_ONLINE_VALIDATION'
sys.path.insert(0, str(S14 / 'CODE'))
import metrics_readonly as metric
metric.ROOT = O / 'RUNS'


def write_csv(path, rows, columns=None):
    if columns is None:
        columns = list(dict.fromkeys(k for r in rows for k in r))
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


def clean_float(value):
    v = float(value)
    if not math.isfinite(v):
        raise ValueError('nonfinite numeric result')
    return v


def score(z):
    if len(z) < 3:
        return dict(ate_rmse_m='', rpe_translation_rmse_m='', rpe_rotation_rmse_deg='')
    m = metric.metrics(z)
    return dict(ate_rmse_m=m['ate_m']['rmse'],
                rpe_translation_rmse_m=m['rpe_translation_m']['rmse'],
                rpe_rotation_rmse_deg=m['rpe_rotation_deg']['rmse'])


def main():
    if not (O / 'VALIDATION/FULL_RESUME_RUNS_COMPLETE.json').is_file():
        raise RuntimeError('FULL_RUNS_INCOMPLETE')
    manifest = list(csv.DictReader((O / '03_RUN_MANIFEST.csv').open(newline='')))
    if len(manifest) != 50:
        raise RuntimeError('MANIFEST_LENGTH_CHANGED')
    results = []
    mechanisms = []
    matched = {}
    for spec in manifest:
        actual_id = effective_id(spec['run_id'])
        d = O / 'RUNS' / actual_id
        raw = json.loads((d / 'result.json').read_text())
        ident = json.loads((d / 'identity.json').read_text())
        if raw['exit_code'] != 0 or raw['actual_frames'] != int(spec['expected_frames']):
            raise RuntimeError('INCOMPLETE_RUN:' + actual_id)
        metric.GT = Path(ident['argv'][3]) / 'groundtruth.txt'
        stamps, gt = metric.load_gt()
        frames, z = metric.load_run(actual_id, stamps, gt)
        valid = {i: item for i, item in z.items() if frames[i]['tracking_ok']}
        matched[spec['run_id']] = valid
        reset_count = (d / 'slam.log').read_text(errors='replace').count('System Reseting')
        t = np.asarray([f['total_frame_ns'] / 1e6 for f in frames])
        track = np.asarray([f['track_ns'] / 1e6 for f in frames])
        loss_intervals = []
        loss_start = None
        for i, frame in enumerate(frames):
            if not frame['tracking_ok'] and loss_start is None:
                loss_start = i
            if frame['tracking_ok'] and loss_start is not None:
                loss_intervals.append((loss_start, i - 1))
                loss_start = None
        if loss_start is not None:
            loss_intervals.append((loss_start, len(frames) - 1))
        (d / 'loss_intervals.json').write_text(json.dumps(loss_intervals))
        native_lost = []
        start = None
        for i, frame in enumerate(frames):
            if int(frame['tracking_state']) == 3 and start is None:
                start = i
            if int(frame['tracking_state']) != 3 and start is not None:
                native_lost.append((start, i - 1))
                start = None
        if start is not None:
            native_lost.append((start, len(frames) - 1))
        (d / 'native_lost_intervals.json').write_text(json.dumps(native_lost))
        a = dict(run_id=actual_id, manifest_run_id=spec['run_id'], sequence=spec['sequence'], arm=spec['arm'],
                 repeat=spec['repeat'], full_process_status='COMPLETE_VALID' if not reset_count else 'COMPLETE_EVALUATION_BLOCKED_RESET',
                 reset_count=reset_count, frames=len(frames), tracking_frames=raw['tracking_ok'],
                 tracking_coverage=raw['tracking_ok'] / len(frames), gt_valid_frames=len(valid),
                 gt_coverage=len(valid) / len(frames), pose_available_frames=raw['pose_available'],
                 not_tracking_intervals=len(loss_intervals), longest_not_tracking_interval=max(
                     (end - start + 1 for start, end in loss_intervals), default=0),
                 native_lost_episodes=len(native_lost), longest_native_lost_interval=max(
                     (end - start + 1 for start, end in native_lost), default=0),
                 mean_full_frame_ms=float(np.mean(t)), p95_full_frame_ms=float(np.percentile(t, 95)),
                 mean_tracking_ms=float(np.mean(track)), p95_tracking_ms=float(np.percentile(track, 95)),
                 full_process_fps=len(frames) / raw['wall_s'], peak_slam_rss_kib=raw['peak_slam_rss_kib'],
                 wall_s=raw['wall_s'])
        a.update(score(valid) if not reset_count else score({}))
        results.append(a)
        # Export Twc trajectories using the identical matrix convention as Stage14.
        trajectory = []
        for f in frames:
            if not f['pose_available']:
                continue
            twc = np.linalg.inv(np.asarray(f['returned_pose'], dtype=float).reshape(4, 4))
            q = Rotation.from_matrix(twc[:3, :3]).as_quat()
            trajectory.append(' '.join(str(v) for v in (f['timestamp'], *twc[:3, 3], *q)))
        (d / 'online_trajectory.tum').write_text('\n'.join(trajectory) + '\n')
        calls = list(csv.DictReader((d / 'stage12_filter.csv').open(newline='')))
        def isum(key):
            return sum(int(x[key]) for x in calls)
        def caller_count(name):
            return sum(x['caller'] == name for x in calls)
        mechanisms.append(dict(run_id=actual_id, manifest_run_id=spec['run_id'], sequence=spec['sequence'], arm=spec['arm'],
                               repeat=spec['repeat'], optimization_calls=len(calls),
                               prefilter_nonnull_slot_sum=isum('before'), postfilter_nonnull_slot_sum=isum('after'),
                               removed_slot_sum=isum('removed'), guard_rollback_calls=isum('rollback'),
                               mask_hit_nonnull_slots=isum('mask_hits'), box_hit_nonnull_slots=isum('box_hits'),
                               bbox_only_before=isum('bbox_only_before'), bbox_only_kept=isum('bbox_only_kept'),
                               bbox_only_final_inliers=isum('bbox_only_final_inliers'),
                               mask_only_before=isum('mask_only_before'), mask_only_kept=isum('mask_only_kept'),
                               mask_only_final_inliers=isum('mask_only_final_inliers'),
                               graph_edge_equals_kept_slot_calls=sum(int(x['g2o_graph_edges']) == int(x['after']) for x in calls),
                               bbox_only_confirmed_graph_nonoutlier_sum=sum(int(x['bbox_only_final_inliers']) for x in calls
                                   if int(x['g2o_graph_edges']) == int(x['after'])),
                               mask_only_confirmed_graph_nonoutlier_sum=sum(int(x['mask_only_final_inliers']) for x in calls
                                   if int(x['g2o_graph_edges']) == int(x['after'])),
                               positive_g2o_graph_edges=sum(max(0, int(x['g2o_graph_edges'])) for x in calls),
                               g2o_graph_edges_unavailable=sum(int(x['g2o_graph_edges']) < 0 for x in calls),
                               tracklocalmap_calls=caller_count('TrackLocalMap'),
                               trackreference_calls=caller_count('TrackReferenceKeyFrame'),
                               trackmotion_calls=caller_count('TrackWithMotionModel')))
    write_csv(O / '04_FULL_RUN_RESULTS.csv', results)
    write_csv(O / '05_MECHANISM_DIAGNOSTIC_RESULTS.csv', mechanisms)

    common = []
    for seq in dict.fromkeys(r['sequence'] for r in manifest):
        group = [r for r in manifest if r['sequence'] == seq]
        keys = set.intersection(*(set(matched[r['run_id']]) for r in group))
        (O / '08_PAPER_READY_TABLES_AND_FIGURES' / ('COMMON_INDICES_' + seq + '.txt')).write_text(
            '\n'.join(str(k) for k in sorted(keys)) + '\n')
        for r in group:
            z = {k: matched[r['run_id']][k] for k in sorted(keys)}
            common.append(dict(run_id=effective_id(r['run_id']), manifest_run_id=r['run_id'], sequence=seq, arm=r['arm'],
                               common_gt_frames=len(keys), **score(z)))
    write_csv(O / '08_PAPER_READY_TABLES_AND_FIGURES/COMMON_FRAME_RESULTS.csv', common)

    tests = []
    rng = np.random.RandomState(17020)
    metrics = [('ate_rmse_m', 'lower_is_better'), ('tracking_coverage', 'higher_is_better')]
    for seq in dict.fromkeys(r['sequence'] for r in manifest):
        for name, direction in metrics:
            b = np.asarray([clean_float(r[name]) for r in results if r['sequence'] == seq and r['arm'] == 'BBOX' and r[name] != ''])
            m = np.asarray([clean_float(r[name]) for r in results if r['sequence'] == seq and r['arm'] == 'MASK' and r[name] != ''])
            if len(b) != 5 or len(m) != 5:
                tests.append(dict(sequence=seq, primary_metric=name, direction=direction,
                                  bbox_n=len(b), mask_n=len(m), bbox_mean='', bbox_sd='',
                                  mask_mean='', mask_sd='', mask_minus_bbox='', hedges_g='',
                                  bootstrap_ci_low='', bootstrap_ci_high='', welch_two_sided_p=1.0,
                                  welch_defined=False, exact_permutation_two_sided_p='',
                                  test_unit='TEST_NOT_AVAILABLE_INCOMPLETE_EVALUATION', bootstrap_seed=17020))
                continue
            p = float(stats.ttest_ind(m, b, equal_var=False).pvalue)
            welch_defined = math.isfinite(p)
            if not welch_defined:
                # A zero-variance Welch contrast is undefined. Never turn it
                # into a manufactured significant result; report permutation.
                p = 1.0
            difference = float(m.mean() - b.mean())
            boots = []
            for _ in range(20000):
                boots.append(float(rng.choice(m, 5, replace=True).mean() - rng.choice(b, 5, replace=True).mean()))
            ci = np.percentile(boots, [2.5, 97.5])
            combined = np.concatenate([m, b])
            extreme = sum(abs(combined[list(ix)].mean() - np.delete(combined, list(ix)).mean())
                          >= abs(difference) - 1e-12 for ix in itertools.combinations(range(10), 5))
            pooled = math.sqrt((4 * m.var(ddof=1) + 4 * b.var(ddof=1)) / 8)
            tests.append(dict(sequence=seq, primary_metric=name, direction=direction,
                              bbox_n=5, mask_n=5, bbox_mean=float(b.mean()), bbox_sd=float(b.std(ddof=1)),
                              mask_mean=float(m.mean()), mask_sd=float(m.std(ddof=1)),
                              mask_minus_bbox=difference, hedges_g=(difference / pooled * (1 - 3 / 31)) if pooled else '',
                              bootstrap_ci_low=float(ci[0]), bootstrap_ci_high=float(ci[1]),
                              welch_two_sided_p=p, welch_defined=welch_defined,
                              exact_permutation_two_sided_p=extreme / 252,
                              test_unit='independent_complete_process', bootstrap_seed=17020))
    sorted_indexes = sorted(range(len(tests)), key=lambda i: tests[i]['welch_two_sided_p'])
    adjusted = 0.0
    for rank, index in enumerate(sorted_indexes):
        adjusted = max(adjusted, min(1.0, (10 - rank) * tests[index]['welch_two_sided_p']))
        tests[index]['holm_adjusted_p'] = adjusted
        tests[index]['holm_0_05'] = adjusted <= .05
    write_csv(O / '06_STATISTICAL_TESTS.csv', tests)
    print('ANALYZED', len(results), 'FULL_RUNS', 'MAIN_TESTS', len(tests), flush=True)


if __name__ == '__main__':
    main()
