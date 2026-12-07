"""Paired means and seed-cluster bootstrap intervals for held-out replay metrics.
Scene cases sharing a seed share motion noise and are not independent samples.
"""
from pathlib import Path
import csv
import json
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def main():
    rows = list(csv.DictReader((ROOT / 'results/five_scenes.csv').open()))
    results = {}
    for profile in ('nominal', 'stress'):
        selected = [r for r in rows if r['profile'] == profile]
        seeds = sorted({int(r['seed']) for r in selected})
        rng = np.random.default_rng(830)
        resamples = rng.integers(0, len(seeds), (10000, len(seeds)))
        results[profile] = {}
        for metric in ('pose_rmse_mm', 'end_pose_error_mm', 'wall_f1'):
            clusters = []
            for seed in seeds:
                values = {m: [float(r[metric]) for r in selected if int(r['seed']) == seed and int(r['mode']) == m] for m in (0, 2)}
                if len(values[0]) != 5 or len(values[2]) != 5:
                    raise ValueError('Expected paired results from all five scenes')
                clusters.append(np.mean(values[2]) - np.mean(values[0]))
            boot = np.asarray(clusters)[resamples].mean(axis=1)
            means = {m: float(np.mean([float(r[metric]) for r in selected if int(r['mode']) == m])) for m in (0, 1, 2)}
            results[profile][metric] = {'old': means[0], 'signed': means[1], 'new': means[2],
                'difference': means[2] - means[0], 'cluster_bootstrap_95': np.quantile(boot, [.025, .975]).tolist()}
    results['method'] = {'bootstrap_repetitions': 10000, 'seed': 830,
                         'cluster_unit': 'random seed; average five scenes before resampling'}
    (ROOT / 'results/analysis_summary.json').write_text(json.dumps(results, indent=2))
    print(json.dumps(results, indent=2))

if __name__ == '__main__':
    main()
