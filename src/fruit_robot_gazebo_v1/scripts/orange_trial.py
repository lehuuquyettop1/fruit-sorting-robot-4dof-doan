#!/usr/bin/env python3
"""Verify a physical sort using Gazebo model poses."""
import argparse
import csv

import numpy as np
import rclpy
from tf2_msgs.msg import TFMessage

from kinematics import forward
from sorting_auto import ARM, FINGERS, Demo

FRUITS = ('orange', 'pear', 'mango', 'apple', 'dragon_fruit')
RADII = dict(zip(FRUITS, (.0325, .0325, .033, .035, .0375)))


class PhysicalTrial(Demo):
    def __init__(self, trace):
        super().__init__()
        self.stage = 'settle'
        self.fruit = 'orange'
        self.final_samples = {}
        self.samples = {}
        self.trace = csv.writer(trace)
        self.trace.writerow(['fruit', 'stage', 'sim_s', 'fruit_x_m', 'fruit_y_m', 'fruit_z_m',
                             'tcp_x_m', 'tcp_y_m', 'tcp_z_m', 'left_m', 'right_m'])
        self.create_subscription(TFMessage, '/world/robot_lab/dynamic_pose/info', self.pose, 10)

    def pose(self, message):
        if not all(j in self.positions for j in ARM + FINGERS):
            return
        for transform in message.transforms:
            name = transform.child_frame_id
            if not name.endswith('_01') or name[:-3] not in FRUITS:
                continue
            fruit = name[:-3]
            if fruit != self.fruit and self.stage != 'final_check':
                continue
            p = transform.transform.translation
            row = (self.sim_seconds(), p.x, p.y, p.z, *forward(self.read(ARM))[:3, 3],
                   *self.read(FINGERS))
            samples = (self.final_samples.setdefault(fruit, []) if self.stage == 'final_check'
                       else self.samples.setdefault(self.stage, []))
            # Ignore multiple deliveries at the same bridged clock tick.
            if not samples or row[0] > samples[-1][0]:
                samples.append(row)
                self.trace.writerow([fruit, self.stage, *row])

    def move(self, fruit, stage, *args, **kwargs):
        self.stage = stage
        super().move(fruit, stage, *args, **kwargs)

    def fingers(self, fruit, stage, *args, **kwargs):
        self.stage = stage
        super().fingers(fruit, stage, *args, **kwargs)

    def data(self, stage):
        values = np.asarray(self.samples.get(stage, []))
        if len(values) < 2 or np.max(np.diff(values[:, 0])) > .25:
            raise RuntimeError(f'Insufficient Gazebo pose samples during {stage}')
        return values

    def run_trial(self, result, fruit):
        self.fruit = fruit
        self.stage = 'settle'
        self.samples.clear()
        grasp = self.grasps[fruit]
        self.wait_sim(.6)
        initial = self.data('settle')[-1, 1:4]
        result.update(start_x_m=initial[0], start_y_m=initial[1], start_z_m=initial[2])
        self.physical_pick(fruit)
        lifted = self.data('lift')[-1, 1:4]
        result['lift_m'] = lifted[2] - initial[2]
        if result['lift_m'] < .050:
            raise RuntimeError('Fruit failed the 50 mm lift')

        self.stage = 'hold'
        self.wait_sim(grasp['hold_command_s'])
        hold = self.data('hold')
        result['hold_s'] = hold[-1, 0] - hold[0, 0]
        result['hold_min_lift_m'] = np.min(hold[:, 3]) - initial[2]
        result['hold_max_drift_m'] = np.max(np.linalg.norm(hold[:, 1:4] - lifted, axis=1))
        if (result['hold_s'] < 5 or result['hold_min_lift_m'] < .050
                or result['hold_max_drift_m'] > .012):
            raise RuntimeError('Fruit failed the five-second hold')

        layout = self.layout[fruit]
        self.move(fruit, 'transfer', layout['pre_drop'])
        transfer = self.data('transfer')
        result['transfer_m'] = np.linalg.norm(transfer[-1, 1:3] - hold[-1, 1:3])
        result['transfer_min_lift_m'] = np.min(transfer[:, 3]) - initial[2]
        result['transfer_max_tcp_error_m'] = np.max(np.linalg.norm(
            transfer[:, 1:4] - transfer[:, 4:7], axis=1))
        if (result['transfer_m'] < .100 or result['transfer_min_lift_m'] < .050
                or result['transfer_max_tcp_error_m'] > .025):
            raise RuntimeError('Fruit failed the airborne transfer')

        drop = self.release_target(fruit)
        self.move(fruit, 'lower', drop, vertical=True)
        before_release = self.data('lower')[-1, 1:4]
        if np.linalg.norm(before_release - drop) > .025:
            raise RuntimeError('Lost orange before commanded release')
        self.fingers(fruit, 'release', grasp['open_width_m'])
        self.move(fruit, 'retreat', layout['pre_drop'], vertical=True)
        self.stage = 'settled'
        self.wait_sim(.6)
        settled = self.data('settled')
        final = settled[-1, 1:4]
        result.update(release_fall_m=before_release[2] - final[2],
                      final_x_m=final[0], final_y_m=final[1], final_z_m=final[2])
        if (result['release_fall_m'] < .050 or abs(final[2] - (.012 + RADII[fruit])) > .008
                or np.max(abs(final[:2] - np.array(layout['drop'][:2]))) > .061
                or np.max(np.linalg.norm(settled[:, 1:4] - final, axis=1)) > .004):
            raise RuntimeError('Fruit did not release and settle in the basket')


FIELDS = [
    'trial', 'fruit', 'status', 'reason', 'start_x_m', 'start_y_m', 'start_z_m', 'lift_m',
    'hold_s', 'hold_min_lift_m', 'hold_max_drift_m', 'transfer_m',
    'transfer_min_lift_m', 'transfer_max_tcp_error_m', 'release_fall_m',
    'final_x_m', 'final_y_m', 'final_z_m', 'end_x_m', 'end_y_m', 'end_z_m',
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('trial', type=int)
    parser.add_argument('output')
    parser.add_argument('--fruit', choices=(*FRUITS, 'all'), default='orange')
    args = parser.parse_args()
    prefix = f'{args.output}/trial_{args.trial:02}'
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true',
                     '-p', f'stage_csv:={prefix}_stages.csv'])
    results = []
    selected = FRUITS if args.fruit == 'all' else (args.fruit,)
    with open(prefix + '_pose.csv', 'w', newline='') as trace:
        node = PhysicalTrial(trace)
        try:
            node.ready()
            for fruit in selected:
                result = {'trial': args.trial, 'fruit': fruit, 'status': 'FAIL'}
                try:
                    if results:
                        previous = results[-1]['fruit']
                        clear = [*node.layout[previous]['pre_drop'][:2], .29]
                        node.move(previous, 'clearance', clear, vertical=True)
                    node.run_trial(result, fruit)
                    result['status'] = 'PASS'
                except (RuntimeError, ValueError) as error:
                    result['reason'] = str(error)
                results.append(result)
                if result['status'] == 'FAIL':
                    break
            if args.fruit == 'all' and all(r['status'] == 'PASS' for r in results):
                node.stage = 'final_check'
                node.wait_sim(1.)
                for result in results:
                    fruit = result['fruit']
                    samples = np.asarray(node.final_samples.get(fruit, []))
                    if len(samples) < 2 or samples[-1, 0] - samples[0, 0] < .6:
                        result.update(status='FAIL', reason='Missing final Gazebo pose trace')
                        continue
                    final = samples[-1, 1:4]
                    result.update(end_x_m=final[0], end_y_m=final[1], end_z_m=final[2])
                    basket = np.asarray(node.layout[fruit]['drop'][:2])
                    if (np.max(abs(final[:2] - basket)) > .061
                            or abs(final[2] - (.012 + RADII[fruit])) > .008
                            or np.max(np.linalg.norm(samples[:, 1:4] - final, axis=1)) > .004):
                        result.update(status='FAIL', reason='Fruit not settled in basket at end')
        finally:
            node.file.close()
            node.destroy_node()
            rclpy.try_shutdown()
    with open(prefix + '_result.csv', 'w', newline='') as output:
        writer = csv.DictWriter(output, fieldnames=FIELDS)
        writer.writeheader()
        writer.writerows(results)
    for result in results:
        print(result, flush=True)
    return int(len(results) != len(selected) or any(r['status'] != 'PASS' for r in results))


if __name__ == '__main__':
    raise SystemExit(main())
