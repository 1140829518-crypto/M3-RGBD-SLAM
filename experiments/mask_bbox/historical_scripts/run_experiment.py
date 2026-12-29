"""Fail-closed, once-only launcher for the preregistered MASK/BBOX study."""
from pathlib import Path
import csv
import hashlib
import json
import os
import subprocess
import sys
import time

O = Path(__file__).resolve().parents[1]
W = O.parent
PUBLIC = W / 'IBGPR_PUBLIC_BASELINE_COMPLETION_20261218_01'
STAGE14 = W / 'IBGPR_STAGE14_FINAL_ONLINE_VALIDATION'
BASE = W / 'IBGPR_STAGE4_ISOLATION_AND_REPLAY_20261215_01'
PHASE = sys.argv[1] if len(sys.argv) == 2 else ''
assert PHASE in ('SMOKE', 'SMOKE_GPU_RETRY', 'FULL')


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def prereq():
    if not (PUBLIC / 'NG_STATIC_BATCH_COMPLETE.json').is_file():
        raise RuntimeError('STATIC_NG_BATCH_NOT_COMPLETE')
    if 'CERTIFIED' not in (PUBLIC / 'FINAL_COMPLETION_AUDIT.log').read_text():
        raise RuntimeError('PUBLIC_COMPARISON_NOT_CERTIFIED')
    build = json.loads((O / 'BUILD/BUILD_IDENTITY.json').read_text())
    if digest(build['library']) != build['library_sha256'] or digest(build['driver']) != build['driver_sha256']:
        raise RuntimeError('ISOLATED_BINARY_IDENTITY_CHANGED')
    if json.loads((O / 'VALIDATION/STATIC_SOURCE_GATE.json').read_text())['status'] != 'PASS':
        raise RuntimeError('SOURCE_GATE_NOT_PASS')
    if not (O / 'VALIDATION/UNIT_PASS.json').is_file():
        raise RuntimeError('UNIT_GATE_NOT_PASS')
    if PHASE == 'FULL' and not (O / 'VALIDATION/SMOKE_ADMISSION.json').is_file():
        raise RuntimeError('SMOKE_GATE_NOT_PASS')
    return build


def specs():
    full = list(csv.DictReader((O / '03_RUN_MANIFEST.csv').open(newline='')))
    if len(full) != 50 or {r['status'] for r in full} != {'PLANNED_NOT_RUN'}:
        raise RuntimeError('PREREGISTERED_MANIFEST_CHANGED')
    if PHASE == 'FULL':
        return full
    rows = [r for r in full if r['sequence'] == '3_walking_xyz' and r['repeat'] == '1']
    if len(rows) != 2 or {r['arm'] for r in rows} != {'MASK', 'BBOX'}:
        raise RuntimeError('SMOKE_MANIFEST_INCOMPLETE')
    for r in rows:
        r['run_id'] = 'SMOKE_' + r['run_id']
        r['expected_frames'] = '120'
    return rows


def reference_index():
    p = O / 'REFERENCE_PREDICTION_HASHES.csv'
    if digest(p) != '657976e9f21ccc7e82016f6c21a318f8602684fdecd58a31187b4eb1a1825f02':
        raise RuntimeError('FROZEN_REFERENCE_CHANGED')
    return {(r['sequence'], int(r['input_index'])): r for r in csv.DictReader(p.open(newline=''))}


def verify_predictions(run_id, sequence, expected, reference):
    rows = [r for r in csv.DictReader((O / 'LOGS' / (PHASE + '_SEG_TIMINGS.csv')).open(newline=''))
            if r['run'] == run_id]
    if len(rows) != expected or {int(r['index']) for r in rows} != set(range(expected)):
        raise RuntimeError('PREDICTION_ROW_COVERAGE_MISMATCH:' + run_id)
    for r in rows:
        old = reference.get((sequence, int(r['index'])))
        if not old or (r['image_sha256'], r['mask_sha256'], r['boxes_sha256']) != (
                old['image_sha256'], old['mask_sha256'], old['boxes_response_sha256']):
            raise RuntimeError('PREDICTION_IDENTITY_MISMATCH:' + run_id + ':' + r['index'])
    return rows


def run_one(r, build, envbase, reference):
    run_id = r['run_id']
    d = O / 'RUNS' / run_id
    d.mkdir()  # Never reuse a partial or failed output.
    expected = int(r['expected_frames'])
    args = [build['driver'], r['vocabulary_path'], r['config_path'], r['input_directory'], r['association_path']]
    if digest(args[2]) != r['config_sha256'] or digest(args[4]) != r['association_sha256']:
        raise RuntimeError('INPUT_CONFIG_HASH_CHANGED:' + run_id)
    env = dict(envbase)
    env.pop('IBGPR_DETECTION_DIRECTORY', None)
    env.update(STAGE12_MODE='2', STAGE12_PERIOD='1', STAGE9_DYNAMIC='1',
               M3_SELECTION_REGION=r['arm'], IBGPR_PREFLIGHT_MAX_FRAMES=str(expected),
               IBGPR_RUN_ID=run_id, ORB_SLAM2_OUTPUT_DIR=str(d), TMPDIR=str(d),
               IBGPR_REPEAT_SEED='31', IBGPR_PREGRAPH_CAPTURE='0', PYTHONDONTWRITEBYTECODE='1')
    env['LD_LIBRARY_PATH'] = str(O / 'BUILD') + ':' + envbase['LD_LIBRARY_PATH']
    identity = dict(run_id=run_id, phase=PHASE, sequence=r['sequence'], arm=r['arm'],
                    repeat=int(r['repeat']), expected_frames=expected, argv=args,
                    library_sha256=build['library_sha256'], driver_sha256=build['driver_sha256'],
                    config_sha256=r['config_sha256'], association_sha256=r['association_sha256'],
                    model_sha256='78558867515e9d9654c52ed87c40c22d90a983bea63450c611cbd8c2b13e3aa2',
                    source_seed=31, parameters={k: env[k] for k in (
                        'STAGE12_MODE', 'STAGE12_PERIOD', 'STAGE9_DYNAMIC', 'M3_SELECTION_REGION',
                        'IBGPR_PREFLIGHT_MAX_FRAMES', 'IBGPR_REPEAT_SEED', 'IBGPR_PREGRAPH_CAPTURE')})
    (d / 'identity.json').write_text(json.dumps(identity, indent=2))
    (O / 'LOGS/ACTIVE_RUN').write_text(run_id)
    start = time.monotonic()
    t0 = time.time()
    mapped = False
    rss_kib = 0
    maps_lines = set()
    with (d / 'slam.log').open('x') as output:
        p = subprocess.Popen(args, cwd=d, env=env, stdout=output, stderr=subprocess.STDOUT)
        (d / 'pid.json').write_text(json.dumps(dict(pid=p.pid, start_unix=t0)))
        while p.poll() is None:
            try:
                maps = Path('/proc/%d/maps' % p.pid).read_text()
                relevant = [x for x in maps.splitlines() if 'libORB_SLAM2' in x or 'libg2o' in x]
                maps_lines.update(relevant)
                mapped = mapped or any(str(O / 'BUILD/libORB_SLAM2.so') in x for x in relevant)
                for line in Path('/proc/%d/status' % p.pid).read_text().splitlines():
                    if line.startswith('VmHWM:'):
                        rss_kib = max(rss_kib, int(line.split()[1]))
            except OSError:
                pass
            time.sleep(.2)
    (d / 'runtime_library_maps.txt').write_text('\n'.join(sorted(maps_lines)) + '\n')
    frame_path = d / 'frames.jsonl'
    frames = [json.loads(x) for x in frame_path.read_text().splitlines()] if frame_path.exists() else []
    result = dict(run_id=run_id, phase=PHASE, sequence=r['sequence'], arm=r['arm'], repeat=int(r['repeat']),
                  exit_code=p.returncode, expected_frames=expected, actual_frames=len(frames),
                  tracking_ok=sum(bool(x['tracking_ok']) for x in frames),
                  pose_available=sum(bool(x['pose_available']) for x in frames),
                  online_seg_calls=sum(int(x['actual_seg']) for x in frames),
                  wall_s=time.monotonic()-start, peak_slam_rss_kib=rss_kib,
                  mapped_isolated_library=mapped, workers_joined='workers_joined,1' in (d / 'slam.log').read_text())
    (d / 'result.json').write_text(json.dumps(result, indent=2))
    pred = verify_predictions(run_id, r['sequence'], expected, reference)
    result['prediction_records'] = len(pred)
    (d / 'result.json').write_text(json.dumps(result, indent=2))
    print(json.dumps(result), flush=True)
    if p.returncode != 0 or len(frames) != expected or not mapped or not result['workers_joined']:
        raise RuntimeError('INCOMPLETE_RUN_PRESERVED:' + run_id)
    if [x['input_index'] for x in frames] != list(range(expected)) or result['online_seg_calls'] != expected:
        raise RuntimeError('FRAME_OR_SEG_COVERAGE_INVALID:' + run_id)
    if not (d / 'stage12_filter.csv').is_file():
        raise RuntimeError('MECHANISM_LOG_MISSING:' + run_id)
    return result


def main():
    build = prereq()
    rows = specs()
    ref = reference_index()
    base_identity = json.loads((STAGE14 / 'RUNS/FULL_3_walking_xyz_M3_R1/identity.json').read_text())
    envbase = base_identity['env']
    active = O / 'LOGS/ACTIVE_RUN'
    if (O / 'LOGS' / (PHASE + '_SEG_READY.json')).exists():
        raise RuntimeError('PHASE_ALREADY_STARTED')
    if active.exists():
        allowed_full = (PHASE == 'FULL' and (O / 'VALIDATION/SMOKE_ADMISSION.json').is_file() and
                        (O / 'VALIDATION/SMOKE_GPU_RETRY_RUNS_COMPLETE.json').is_file())
        allowed_gpu_retry = (PHASE == 'SMOKE_GPU_RETRY' and active.read_text() == 'NO_ACTIVE_SMOKE' and
                             not (O / 'VALIDATION/SMOKE_RUNS_COMPLETE.json').exists() and
                             not list((O / 'RUNS').iterdir()) and
                             (O / 'LOGS/SMOKE_SEG_STOP').is_file())
        if not (allowed_full or allowed_gpu_retry):
            raise RuntimeError('ACTIVE_RUN_CONTROL_FILE_EXISTS')
    active.write_text('NO_ACTIVE_' + PHASE)
    service_log = (O / 'LOGS' / (PHASE + '_SEG_SERVICE.log')).open('x')
    service_env = dict(os.environ)
    service_env.update(M3_VALIDATION_PHASE=PHASE, PYTHONDONTWRITEBYTECODE='1')
    service = subprocess.Popen(['python3', '-B', str(O / 'SOURCE/FULL_seg_service.py')],
                               cwd=O, env=service_env, stdout=service_log, stderr=subprocess.STDOUT)
    try:
        ready_path = O / 'LOGS' / (PHASE + '_SEG_READY.json')
        for _ in range(2400):
            if ready_path.is_file():
                break
            if service.poll() is not None:
                raise RuntimeError('SEMANTIC_SERVICE_INIT_FAILED')
            time.sleep(.1)
        else:
            raise RuntimeError('SEMANTIC_SERVICE_INIT_TIMEOUT')
        ready = json.loads(ready_path.read_text())
        if ready['sha256'] != '78558867515e9d9654c52ed87c40c22d90a983bea63450c611cbd8c2b13e3aa2':
            raise RuntimeError('MODEL_IDENTITY_MISMATCH')
        results = []
        for r in rows:
            if service.poll() is not None:
                raise RuntimeError('SEMANTIC_SERVICE_DIED')
            results.append(run_one(r, build, envbase, ref))
        (O / 'VALIDATION' / (PHASE + '_RUNS_COMPLETE.json')).write_text(json.dumps(
            dict(phase=PHASE, runs=len(results), run_ids=[x['run_id'] for x in results]), indent=2))
    finally:
        (O / 'LOGS' / (PHASE + '_SEG_STOP')).write_text('controller finished or stopped after failure\n')
        try:
            service.wait(timeout=90)
        finally:
            service_log.close()


if __name__ == '__main__':
    main()
