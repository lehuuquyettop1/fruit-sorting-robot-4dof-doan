#!/usr/bin/env python3
"""Start a fresh Fortress world for every trial."""
import argparse
import csv
import os
from pathlib import Path
import random
import shutil
import signal
import subprocess
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory

from orange_trial import FIELDS, FRUITS


def make_world(source, destination, rate, offsets):
    tree = ET.parse(source)
    world = tree.getroot().find('world')
    world.find('physics/real_time_factor').text = str(rate)
    for plugin in world.findall('plugin'):
        if plugin.get('name') == 'ignition::gazebo::systems::Sensors':
            world.remove(plugin)
    for fruit, (dx, dy) in offsets.items():
        pose = world.find(f"model[@name='{fruit}_01']/pose")
        values = [float(value) for value in pose.text.split()]
        values[0] += dx
        values[1] += dy
        pose.text = ' '.join(map(str, values))
    tree.write(destination, encoding='utf-8', xml_declaration=True)


def stop(launch):
    try:
        os.killpg(launch.pid, signal.SIGINT)
    except ProcessLookupError:
        pass
    try:
        launch.wait(timeout=8)
    except subprocess.TimeoutExpired:
        pass
    # The Fortress Ruby wrapper can exit while its server is still running.
    try:
        os.killpg(launch.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    launch.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--trials', type=int, default=20)
    parser.add_argument('--start-trial', type=int, default=1)
    parser.add_argument('--replay-from', type=Path, help='Prior batch directory with world files')
    parser.add_argument('--rate', type=float, default=1)
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--jitter-mm', type=float, default=2)
    parser.add_argument('--fruit', choices=(*FRUITS, 'all', 'each'), default='orange')
    args = parser.parse_args()
    if min(args.trials, args.start_trial) < 1 or args.rate <= 0 or args.jitter_mm < 0:
        parser.error('trials and rate must be positive')
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)
    os.environ.update(ROS_DOMAIN_ID='54', IGN_PARTITION='fruit_robot_v24_baseline',
                      ROS_LOG_DIR=str(output / 'ros'))
    share = Path(get_package_share_directory('fruit_robot_gazebo_v1'))
    rng = random.Random(args.seed)
    jitter = args.jitter_mm / 1000
    source = share / 'worlds/fruit_sorting.sdf'
    selections = FRUITS if args.fruit == 'each' else (args.fruit,)
    trial_numbers = range(args.start_trial, args.start_trial + args.trials)
    schedule = [(fruit, trial) for trial in trial_numbers for fruit in selections]
    counts = {fruit: 0 for fruit in selections}
    with (output / 'results.csv').open('w', newline='') as summary:
        writer = csv.DictWriter(summary, fieldnames=FIELDS)
        writer.writeheader()
        for fruit, trial in schedule:
            trial_output = output / fruit
            trial_output.mkdir(exist_ok=True)
            prefix = trial_output / f'trial_{trial:02}'
            world = Path(f'{prefix}_world.sdf')
            models = FRUITS if fruit == 'all' else (fruit,)
            offsets = {model: (rng.uniform(-jitter, jitter), rng.uniform(-jitter, jitter))
                       for model in models}
            if args.replay_from:
                shutil.copyfile(args.replay_from / fruit / world.name, world)
            else:
                make_world(source, world, args.rate, offsets)
            with Path(f'{prefix}_sim.log').open('w') as sim:
                launch = subprocess.Popen(
                    ['ros2', 'launch', 'fruit_robot_gazebo_v1', 'sorting_scene.launch.py',
                     'headless:=true', 'camera:=false', f'world:={world}'], stdout=sim,
                    stderr=subprocess.STDOUT, start_new_session=True)
                try:
                    with Path(f'{prefix}_run.log').open('w') as log:
                        command = ['ros2', 'run', 'fruit_robot_gazebo_v1', 'orange_trial.py',
                                   str(trial), str(trial_output), '--fruit', fruit]
                        subprocess.run(command, stdout=log, stderr=subprocess.STDOUT,
                                       timeout=240 if fruit == 'all' else 100)
                except subprocess.TimeoutExpired:
                    pass
                finally:
                    stop(launch)
            result = Path(f'{prefix}_result.csv')
            if result.exists():
                with result.open(newline='') as report:
                    rows = {row['fruit']: row for row in csv.DictReader(report)}
            else:
                rows = {}
            for model in models:
                row = rows.get(model, {'trial': trial, 'fruit': model, 'status': 'FAIL',
                                       'reason': 'Trial exited without metrics'})
                writer.writerow(row)
                print(f"{model} {trial}: {row['status']} {row.get('reason', '')}", flush=True)
            summary.flush()
            counts[fruit] += all(rows.get(model, {}).get('status') == 'PASS' for model in models)
    for fruit, count in counts.items():
        print(f'{fruit}: {count}/{args.trials} passed', flush=True)
    return int(any(count / args.trials < .95 for count in counts.values()))


if __name__ == '__main__':
    raise SystemExit(main())
