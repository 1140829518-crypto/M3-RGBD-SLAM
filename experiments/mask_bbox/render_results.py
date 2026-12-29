"""Create paper-ready scoped tables and primary metric figure from completed runs."""
from pathlib import Path
import csv
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

O = Path(__file__).resolve().parents[1]
D = O / '08_PAPER_READY_TABLES_AND_FIGURES'
RUNS = list(csv.DictReader((O / '04_FULL_RUN_RESULTS.csv').open(newline='')))
TESTS = list(csv.DictReader((O / '06_STATISTICAL_TESTS.csv').open(newline='')))
SEQS = ('3_walking_xyz', '3_walking_rpy', '3_walking_halfsphere',
        'rgbd_bonn_person_tracking', 'rgbd_bonn_synchronous')
LABELS = ('walking xyz', 'walking rpy', 'walking halfsphere',
          'Bonn person', 'Bonn synchronous')


def fmt(seq, arm, field, digits=4):
    values = [float(x[field]) for x in RUNS if x['sequence'] == seq and x['arm'] == arm and x[field] != '']
    if len(values) != 5:
        return 'INCOMPLETE'
    return ('%.' + str(digits) + 'f ± %.' + str(digits) + 'f') % (
        statistics.mean(values), statistics.stdev(values))


def main():
    if len(RUNS) != 50 or len(TESTS) != 10:
        raise RuntimeError('full result or test table incomplete')
    if any(x['ate_rmse_m'] == '' for x in RUNS):
        raise RuntimeError('ATE evaluation blocked in at least one full run; paper plot requires qualified runs')
    lines = ['# 同模型 MASK/BBOX 五序列完整进程对照', '',
             '数值为五次独立进程均值 ± 样本标准差；每个动态序列两臂各五次。',
             'ATE 单位 m；覆盖率为全部输入帧中 Tracking OK 的比例；时间含逐帧在线语义请求与原生跟踪。',
             '', '| 序列 | BBOX ATE | MASK ATE | BBOX Tracking | MASK Tracking | 主检验 Holm p：ATE / Tracking |',
             '|---|---:|---:|---:|---:|---:|']
    for seq, label in zip(SEQS, LABELS):
        p = {t['primary_metric']: t['holm_adjusted_p'] for t in TESTS if t['sequence'] == seq}
        lines.append('| %s | %s | %s | %s | %s | %.4g / %.4g |' % (
            label, fmt(seq, 'BBOX', 'ate_rmse_m'), fmt(seq, 'MASK', 'ate_rmse_m'),
            fmt(seq, 'BBOX', 'tracking_coverage'), fmt(seq, 'MASK', 'tracking_coverage'),
            float(p['ate_rmse_m']), float(p['tracking_coverage'])))
    lines += ['', '## 次要指标与成本', '',
              '| 序列 | 组别 | 平移 RPE m | 旋转 RPE deg | GT 覆盖率 | 整帧 ms | P95 ms | 进程 FPS |',
              '|---|---|---:|---:|---:|---:|---:|---:|']
    for seq, label in zip(SEQS, LABELS):
        for arm in ('BBOX', 'MASK'):
            lines.append('| %s | %s | %s | %s | %s | %s | %s | %s |' % (
                label, arm, fmt(seq, arm, 'rpe_translation_rmse_m'),
                fmt(seq, arm, 'rpe_rotation_rmse_deg'), fmt(seq, arm, 'gt_coverage'),
                fmt(seq, arm, 'mean_full_frame_ms', 2), fmt(seq, arm, 'p95_full_frame_ms', 2),
                fmt(seq, arm, 'full_process_fps', 2)))
    lines += ['', '完整运行原值见 `../04_FULL_RUN_RESULTS.csv`；预注册主家族与效应区间见 `../06_STATISTICAL_TESTS.csv`。',
              '共同有效帧结果见 `COMMON_FRAME_RESULTS.csv`。']
    (D / 'PAPER_TABLES.md').write_text('\n'.join(lines) + '\n')
    fig, axes = plt.subplots(2, 1, figsize=(11, 8.2), sharex=True, constrained_layout=True)
    x = np.arange(len(SEQS))
    for aidx, (field, ylabel) in enumerate((('ate_rmse_m', 'ATE RMSE (m)'),
                                            ('tracking_coverage', 'Tracking coverage'))):
        ax = axes[aidx]
        for arm, shift, color in (('BBOX', -.18, '#d98f2b'), ('MASK', .18, '#2878b5')):
            means = [statistics.mean(float(r[field]) for r in RUNS if r['sequence'] == seq and r['arm'] == arm)
                     for seq in SEQS]
            sds = [statistics.stdev(float(r[field]) for r in RUNS if r['sequence'] == seq and r['arm'] == arm)
                   for seq in SEQS]
            ax.bar(x + shift, means, width=.34, yerr=sds, capsize=3, label=arm, color=color)
        ax.set_ylabel(ylabel)
        ax.grid(axis='y', alpha=.2)
        if aidx == 0:
            ax.legend(frameon=False)
    axes[-1].set_xticks(x, LABELS, rotation=10)
    fig.suptitle('Same YOLOv5s-seg predictions; region granularity is the only active selection factor')
    fig.savefig(D / 'MASK_BBOX_PRIMARY.png', dpi=220)
    fig.savefig(D / 'MASK_BBOX_PRIMARY.pdf')
    plt.close(fig)
    print('PAPER_TABLE_AND_FIGURE_READY')


if __name__ == '__main__':
    main()
