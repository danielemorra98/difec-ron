#!/usr/bin/env python3
"""Plot horizontal formation and relative heading errors from a ROS 2 bag."""

import argparse
import csv
from itertools import combinations
import json
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.serialization import deserialize_message
from rosbag2_py import ConverterOptions, SequentialReader, StorageOptions


def read_formation(path):
    with path.open(newline='') as stream:
        return {
            row['uav_name'].strip(): (float(row['position_x']), float(row['position_y']), float(row['heading']))
            for row in csv.DictReader(stream, skipinitialspace=True)
        }


def read_samples(bag, names, start_ns, end_ns):
    topics = {f'/multirotor_simulator/{name}/odom': name for name in names}
    reader = SequentialReader()
    reader.open(StorageOptions(uri=str(bag)), ConverterOptions('', ''))
    available = {topic.name for topic in reader.get_all_topics_and_types()}
    if missing := topics.keys() - available:
        raise ValueError(f'Bag is missing odometry topics: {", ".join(sorted(missing))}')

    frames = {}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in topics:
            continue
        msg = deserialize_message(raw, Odometry)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if not start_ns <= stamp < end_ns:
            continue
        position, q = msg.pose.pose.position, msg.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))
        frames.setdefault(stamp, {})[topics[topic]] = (position.x, position.y, yaw)

    synchronized = [(stamp, [poses[name] for name in names])
                    for stamp, poses in sorted(frames.items()) if len(poses) == len(names)]
    if not synchronized:
        raise ValueError('No synchronized odometry in the requested interval. Check the phase times.')
    stamps, poses = zip(*synchronized)
    return np.array(stamps, dtype=np.int64), np.array(poses)


def compute_errors(desired, poses, edges):
    edge_errors, heading_errors = [], []
    for a, b in edges:
        desired_distance = np.linalg.norm(desired[b, :2] - desired[a, :2])
        distance = np.linalg.norm(poses[:, b, :2] - poses[:, a, :2], axis=1)
        edge_errors.append(distance - desired_distance)
        heading_error = (poses[:, b, 2] - poses[:, a, 2]) - (desired[b, 2] - desired[a, 2])
        heading_errors.append(np.rad2deg(np.arctan2(np.sin(heading_error), np.cos(heading_error))))
    return np.array(edge_errors).T, np.array(heading_errors).T


def make_plots(output, stamps, edges, heading, labels, phases):
    elapsed = (stamps - phases[0]['start_ns']) / 1e9
    edge_rmse = np.sqrt(np.mean(edges**2, axis=1))
    heading_rmse = np.sqrt(np.mean(heading**2, axis=1))
    metrics = (edge_rmse, heading_rmse)
    metric_labels = ('Instantaneous RMSE deviation (m)', 'Instantaneous RMSE heading (°)')
    colors = ('#2176ae', '#a6532b')
    phase_masks = [(stamps >= phase['start_ns']) & (stamps < phase['end_ns']) for phase in phases]
    for phase, mask in zip(phases, phase_masks):
        if not np.any(mask):
            raise ValueError(f"No synchronized odometry for {phase['mode']}.")

    fig, axes = plt.subplots(3, 1, figsize=(10, 7), sharex=True, layout='constrained')
    title = ('Formation tracking through the controller switch' if len(phases) > 1
             else f"Formation tracking · {phases[0]['mode']}")
    fig.suptitle(title, fontweight='bold')
    for axis, values, ylabel in zip(axes[:2], metrics, metric_labels):
        axis.plot(elapsed, values, color='#243447', linewidth=1.5)
        axis.set_ylabel(ylabel)
    for i, label in enumerate(labels):
        axes[2].plot(elapsed, edges[:, i], label=label, linewidth=1.2)
    axes[2].axhline(0, color='#777777', linewidth=0.8)
    axes[2].legend(ncol=len(labels), loc='best', fontsize=9)
    axes[2].set(ylabel='Signed edge error (m)', xlabel='Simulation seconds since DIFEC enabled')
    for axis in axes:
        for i, phase in enumerate(phases):
            start = (phase['start_ns'] - phases[0]['start_ns']) / 1e9
            end = (phase['end_ns'] - phases[0]['start_ns']) / 1e9
            axis.axvspan(start, end, color=colors[i], alpha=0.09)
            if axis is axes[0]:
                axis.text((start + end) / 2, 0.97, phase['mode'], transform=axis.get_xaxis_transform(),
                          ha='center', va='top', color=colors[i], fontweight='bold')
        axis.grid(axis='y', alpha=0.25)
    fig.savefig(output / 'formation_timeline.png', dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True, layout='constrained')
    fig.suptitle('Tracking error from each phase start', fontweight='bold')
    summary = []
    for phase, mask, color in zip(phases, phase_masks, colors):
        phase_time = (stamps[mask] - phase['start_ns']) / 1e9
        for axis, values, ylabel in zip(axes, metrics, metric_labels):
            axis.plot(phase_time, values[mask], label=phase['mode'], color=color, linewidth=1.4)
            axis.set_ylabel(ylabel)
            axis.grid(alpha=0.25)
        summary.append({
            'phase': phase['mode'],
            'synchronized_samples': int(mask.sum()),
            'edge_rmse_m': float(np.sqrt(np.mean(edge_rmse[mask]**2))),
            'heading_rmse_deg': float(np.sqrt(np.mean(heading_rmse[mask]**2))),
        })
    axes[0].legend()
    axes[1].set_xlabel('Simulation seconds since phase start')
    fig.savefig(output / 'phase_comparison.png', dpi=180)
    plt.close(fig)
    with (output / 'phase_metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=summary[0].keys())
        writer.writeheader()
        writer.writerows(summary)


def compare_runs(batch, output, final_window):
    runs = {}
    for path in sorted(batch.glob('*/run.json')):
        metadata = json.loads(path.read_text())
        if metadata['status'] != 'complete':
            raise ValueError(f'Incomplete experiment at {path.parent}')
        mode = metadata['design']
        if mode not in ('difec', 'difec-ron'):
            raise ValueError(f'Expected a fresh single-controller run at {path.parent}')
        key = (metadata['sensor_seed'], mode)
        if key in runs:
            raise ValueError(f'Duplicate run for seed {key[0]} and mode {mode}')
        runs[key] = (path.parent, metadata)

    noise_models = {record.get('noise_model', 'uvdar') for _, record in runs.values()}
    if len(noise_models) > 1:
        raise ValueError('Use a separate matched batch for each noise model.')

    seeds = sorted({seed for seed, _ in runs})
    modes = ('difec', 'difec-ron')
    if not seeds or any((seed, mode) not in runs for seed in seeds for mode in modes):
        raise ValueError('The batch must contain one DIFEC and one DIFEC-RON run per seed.')
    durations = {record['phase_duration_s'] for _, record in runs.values()}
    if len(durations) != 1 or not 0 < final_window <= next(iter(durations)):
        raise ValueError('Runs must have equal durations and contain the requested final window.')
    duration = next(iter(durations))

    source_dir = next(iter(runs.values()))[0]
    config_files = ('formation.csv', 'mrs_simulation.launch.py',
                    *[str(p.relative_to(source_dir)) for p in (source_dir / 'mrs_simulation').glob('*.yaml')])
    for directory, _ in runs.values():
        for filename in config_files:
            if (directory / filename).read_bytes() != (source_dir / filename).read_bytes():
                raise ValueError(f'Configuration mismatch at {directory / filename}')

    formation = read_formation(source_dir / 'formation.csv')
    names = list(formation)
    desired = np.array(list(formation.values()))
    pairs = list(combinations(range(len(names)), 2))
    results = []
    curves = {mode: [] for mode in modes}
    for seed in seeds:
        for mode in modes:
            directory, metadata = runs[(seed, mode)]
            phase, = metadata['phases']
            start, end = phase['start_ns'], phase['end_ns']
            stamps, poses = read_samples(directory / 'bag', names, start, end)
            time = (stamps - start) / 1e9
            edge, heading = compute_errors(desired, poses, pairs)
            rmses = np.sqrt(np.mean(edge**2, axis=1)), np.sqrt(np.mean(heading**2, axis=1))
            curves[mode].append((time, rmses))
            final = stamps >= end - round(final_window * 1e9)
            if final.sum() < 2:
                raise ValueError(f'Insufficient samples in final window at {directory}')
            results.append({
                'seed': seed, 'mode': phase['mode'],
                'initial_edge_rmse_m': float(rmses[0][0]),
                'edge_rmse_m': float(np.sqrt(np.mean(rmses[0]**2))),
                'final_edge_rmse_m': float(np.sqrt(np.mean(rmses[0][final]**2))),
                'heading_rmse_deg': float(np.sqrt(np.mean(rmses[1]**2))),
                'final_heading_rmse_deg': float(np.sqrt(np.mean(rmses[1][final]**2))),
            })

    output.mkdir(parents=True, exist_ok=True)
    with (output / 'matched_metrics.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=results[0].keys())
        writer.writeheader()
        writer.writerows(results)

    colors = ('#2176ae', '#a6532b')
    labels = ('DIFEC', 'DIFEC-RON')
    fig, axes = plt.subplots(2, 1, figsize=(9, 6), sharex=True, layout='constrained')
    fig.suptitle(f'Fresh-start formation tracking · {len(seeds)} matched seeds', fontweight='bold')
    for axis, index, ylabel in zip(
        axes,
        (0, 1),
        ('Instantaneous RMSE spacing (m)', 'Instantaneous RMSE relative (°)'),
    ):
        axis.axvspan(duration - final_window, duration, color='#7a8a99', alpha=0.15)
        for mode, color, label in zip(modes, colors, labels):
            for time, rmse in curves[mode][1:]:
                axis.plot(time, rmse[index], color=color, alpha=0.22, linewidth=0.9)
            time, rmse = curves[mode][0]
            axis.plot(time, rmse[index], color=color, linewidth=2, zorder=3,
                      label=f'{label} (seed {seeds[0]})')
        axis.set_ylabel(ylabel)
        axis.grid(axis='y', alpha=0.25)
    axes[0].legend()
    axes[1].set(xlabel='Simulation seconds since control enabled', xlim=(0, duration))
    fig.savefig(output / 'matched_convergence.png', dpi=180)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(8, 4), layout='constrained')
    fig.suptitle(f'Final {final_window:g} simulation seconds · one line per seed', fontweight='bold')
    fields = ('final_edge_rmse_m', 'final_heading_rmse_deg')
    for axis, field, ylabel in zip(
        axes,
        fields,
        ('Final-window RMSE spacing (m)', 'Final-window RMSE relative (°)'),
    ):
        for seed in seeds:
            values = [row[field] for row in results if row['seed'] == seed]
            axis.plot((0, 1), values, '-o', color='#526777', alpha=0.75)
            axis.annotate(str(seed), (1, values[1]), xytext=(7, 0), textcoords='offset points', va='center')
        axis.set(xticks=[0, 1], xticklabels=labels, xlim=(-0.25, 1.34), ylabel=ylabel)
        axis.grid(axis='y', alpha=0.25)
    fig.savefig(output / 'matched_final_window.png', dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path, help='Experiment directory or ROS 2 bag directory')
    parser.add_argument('--formation', type=Path, help='Formation CSV for a standalone bag')
    parser.add_argument('--phase-times', type=float, nargs=3, metavar=('START', 'SWITCH', 'END'),
                        help='Absolute ROS simulation timestamps in seconds for a standalone bag')
    parser.add_argument('--output', type=Path, help='Plot directory (default: plots beside the bag)')
    parser.add_argument('--compare', action='store_true', help='Compare matched fresh-start runs inside a batch directory')
    parser.add_argument('--final-window', type=float, default=5, help='Final simulation seconds used for matched-run metrics')
    args = parser.parse_args()
    run = args.run.resolve()
    if args.compare:
        output = args.output or run / 'plots'
        compare_runs(run, output, args.final_window)
        print(f'Wrote matched-run plots and metrics to {output.resolve()}')
        return
    bag = run / 'bag' if (run / 'bag' / 'metadata.yaml').is_file() else run
    metadata = bag.parent / 'run.json'
    if args.phase_times:
        start, switch, end = [round(value * 1e9) for value in args.phase_times]
        if not start < switch < end:
            parser.error('--phase-times must be increasing')
        phases = [
            {'mode': 'DIFEC', 'start_ns': start, 'end_ns': switch},
            {'mode': 'DIFEC-RON', 'start_ns': switch, 'end_ns': end},
        ]
    elif metadata.is_file():
        record = json.loads(metadata.read_text())
        if record['status'] != 'complete':
            parser.error('This run did not complete. Check recorder.log and run.json.')
        phases = record['phases']
    else:
        parser.error('Supply --phase-times for a bag without run.json.')

    formation = args.formation or bag.parent / 'formation.csv'
    if not formation.is_file():
        parser.error('Supply --formation for a bag without a saved formation.csv.')
    desired = read_formation(formation)
    names = list(desired)
    pairs = list(combinations(range(len(names)), 2))
    if not pairs:
        parser.error('The formation must contain at least two UAVs.')
    stamps, poses = read_samples(bag, names, phases[0]['start_ns'], phases[-1]['end_ns'])
    edges, heading = compute_errors(np.array(list(desired.values())), poses, pairs)
    output = args.output or bag.parent / 'plots'
    output.mkdir(parents=True, exist_ok=True)
    make_plots(output, stamps, edges, heading, [f'{names[a]}–{names[b]}' for a, b in pairs], phases)
    print(f'Wrote plots and phase metrics to {output.resolve()}')


if __name__ == '__main__':
    main()
