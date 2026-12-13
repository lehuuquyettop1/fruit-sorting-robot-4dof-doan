#!/usr/bin/env python3
"""Plot per-trial metrics and representative pose phases from a batch directory."""
import argparse
import csv
from pathlib import Path

import matplotlib.pyplot as plt

plt.switch_backend('Agg')

FRUITS = ('orange', 'pear', 'mango', 'apple', 'dragon_fruit')
LABELS = ('Orange', 'Pear', 'Mango', 'Apple', 'Dragon fruit')
COLORS = ('#d56716', '#709333', '#bd9212', '#ba4355', '#754ba1')


def read_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def plot_metrics(root, results):
    figure, axes = plt.subplots(2, 2, figsize=(11, 7), constrained_layout=True)
    metrics = (
        ('lift_m', 'Lift (mm)', 1000, 50),
        ('hold_s', 'Continuous hold (s)', 1, 5),
        ('transfer_m', 'Airborne horizontal travel (mm)', 1000, 100),
        ('release_fall_m', 'Release fall (mm)', 1000, None),
    )
    for axis, (key, label, unit, threshold) in zip(axes.flat, metrics):
        for name, title, color in zip(FRUITS, LABELS, COLORS):
            rows = [r for r in results if r['fruit'] == name and r[key]]
            for status, marker in (('PASS', 'o'), ('FAIL', 'x')):
                subset = [r for r in rows if r['status'] == status]
                if subset:
                    axis.scatter([int(r['trial']) for r in subset],
                                 [float(r[key]) * unit for r in subset],
                                 s=22, color=color, marker=marker,
                                 label=title if status == 'PASS' else f'{title} (failed trial)')
        if threshold is not None:
            axis.axhline(threshold, color='#444444', linestyle='--', linewidth=1)
        axis.set_xlabel('Trial')
        axis.set_ylabel(label)
        axis.set_xticks([1, 5, 10, 15, 20])
        axis.grid(alpha=.2)
    axes.flat[0].legend(fontsize=8, ncol=2)
    figure.suptitle('Physical fruit grasp validation')
    figure.savefig(root / 'grasp_metrics.png', dpi=180)
    plt.close(figure)


def plot_poses(root, results):
    figure, axes = plt.subplots(2, 1, figsize=(11, 7), constrained_layout=True)
    phases = {'lift', 'hold', 'transfer', 'lower', 'release', 'retreat', 'settled'}
    for fruit, title, color in zip(FRUITS, LABELS, COLORS):
        passing = next((r for r in results if r['fruit'] == fruit and r['status'] == 'PASS'), None)
        if passing is None:
            continue
        trace = read_csv(root / fruit / f"trial_{int(passing['trial']):02}_pose.csv")
        trace = [r for r in trace if r['stage'] in phases]
        start = float(trace[0]['sim_s'])
        x0, y0, z0 = [float(passing[f'start_{axis}_m']) for axis in 'xyz']
        elapsed = [float(r['sim_s']) - start for r in trace]
        height = [(float(r['fruit_z_m']) - z0) * 1000 for r in trace]
        displacement = [1000 * ((float(r['fruit_x_m']) - x0) ** 2
                                + (float(r['fruit_y_m']) - y0) ** 2) ** .5 for r in trace]
        axes[0].plot(elapsed, height, color=color, label=title)
        axes[1].plot(elapsed, displacement, color=color)
    axes[0].set_ylabel('Height above start (mm)')
    axes[0].legend(ncol=3)
    axes[1].set_ylabel('XY displacement from start (mm)')
    axes[1].set_xlabel('Simulated seconds since lift started')
    for axis in axes:
        axis.grid(alpha=.2)
    figure.suptitle('Gazebo fruit poses from the first passing trial per class')
    figure.savefig(root / 'grasp_pose_profiles.png', dpi=180)
    plt.close(figure)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    root = parser.parse_args().batch
    results = read_csv(root / 'results.csv')
    plot_metrics(root, results)
    plot_poses(root, results)


if __name__ == '__main__':
    main()
