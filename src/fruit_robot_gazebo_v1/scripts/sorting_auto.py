#!/usr/bin/env python3
"""Nominal-layout physical pick/place demo. No teleportation or AI."""
import csv, json, time
from queue import Queue, Empty
from threading import Thread
from pathlib import Path
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from ament_index_python.packages import get_package_share_directory
from kinematics import forward, top_down
from trajectory import nearest, joint_path, vertical_path, guard_j1_target
ARM=['joint_1','joint_2','joint_3','joint_4']; FINGERS=['left_finger_joint','right_finger_joint']
HOME=np.array([np.pi/2,1.,-1.5,-1.07079632679])
class Demo(Node):
    def __init__(self):
        super().__init__('sorting_auto'); self.declare_parameter('fruit','orange'); self.declare_parameter('confirm_grasp',True)
        self.positions={}; self.velocities={}; self.received=0.
        self.create_subscription(JointState,'/joint_states',self.state,qos_profile_sensor_data)
        self.arm=self.create_publisher(JointTrajectory,'/arm_controller/joint_trajectory',10)
        self.grip=self.create_publisher(JointTrajectory,'/gripper_controller/joint_trajectory',10)
        self.layout=json.loads((Path(get_package_share_directory('fruit_robot_gazebo_v1'))/'config/layout.json').read_text())
        self.grasps=json.loads((Path(get_package_share_directory('fruit_robot_gazebo_v1'))/'config/fruit_grasps.json').read_text())
        self.grasp=self.grasps['orange']
        self.declare_parameter('stage_csv', '')
        self.logpath=Path(self.get_parameter('stage_csv').value or Path.cwd()/('fruit_v21_'+time.strftime('%Y%m%d_%H%M%S')+'.csv')); self.file=self.logpath.open('w',newline=''); self.writer=csv.writer(self.file); self.writer.writerow(['fruit','stage','status','wall_elapsed_s','tcp_x_m','tcp_y_m','tcp_z_m','joint_max_error_rad','grasp_verified']); self.file.flush()
    def state(self,msg):
        self.positions.update(zip(msg.name,msg.position)); self.velocities.update(zip(msg.name,msg.velocity)); self.received=time.monotonic()
    def read(self,names): return np.array([self.positions[j] for j in names])
    def spin(self): rclpy.spin_once(self,timeout_sec=.05)
    def sim_seconds(self):
        return self.get_clock().now().nanoseconds / 1e9

    def wait_sim(self, duration):
        start = self.sim_seconds()
        deadline = time.monotonic() + duration * 5 + 8
        while self.sim_seconds() - start < duration:
            if time.monotonic() > deadline:
                raise RuntimeError('Simulation clock stalled')
            self.spin()

    def ready(self):
        deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            self.spin()
            if all(j in self.positions for j in ARM+FINGERS) and self.arm.get_subscription_count() and self.grip.get_subscription_count(): return
        raise RuntimeError('No joint feedback or controller subscriber')
    def send(self,pub,names,path,contact=False):
        if not pub.get_subscription_count(): raise RuntimeError('Controller not subscribed')
        msg=JointTrajectory(); msg.joint_names=names
        for t,q,v in path:
            p=JointTrajectoryPoint(); p.positions=list(map(float,q)); p.velocities=list(map(float,v)); ns=round((float(t)+.05)*1e9); p.time_from_start.sec=ns//10**9; p.time_from_start.nanosec=ns%10**9; msg.points.append(p)
        start=time.monotonic(); end=float(path[-1][0]); sim_start=self.get_clock().now().nanoseconds; pub.publish(msg); target=np.array(path[-1][1]); stable=0
        while time.monotonic()-start<max(25.,end*5+12):
            self.spin(); elapsed=(self.get_clock().now().nanoseconds-sim_start)/1e9
            if time.monotonic()-self.received>3: raise RuntimeError('Joint feedback stopped')
            err=float(np.max(abs(self.read(names)-target)))
            speed=max(abs(self.velocities.get(j,float('inf'))) for j in names)
            if elapsed>=end+.05 and speed<(.015 if names==FINGERS else .03) and (err<(.004 if names==FINGERS else .008) or contact):
                stable+=1
                if stable>=5: return err
            else: stable=0
        raise RuntimeError('Trajectory timeout / simulation paused / target not reached')
    def record(self,fruit,stage,start,err,status='reached',verified=''):
        p=forward(self.read(ARM))[:3,3]; self.writer.writerow([fruit,stage,status,time.monotonic()-start,*p,err,verified]); self.file.flush(); self.get_logger().info(f'{fruit}: {stage}: {status}; TCP={p.round(4)}')
    def move(self,fruit,stage,goal,vertical=False,joint=False):
        start=time.monotonic(); q=self.read(ARM)
        path=vertical_path(q,goal) if vertical else joint_path(q,np.asarray(goal) if joint else nearest(top_down(*goal),q))
        err=self.send(self.arm,ARM,path); self.record(fruit,stage,start,err)
    def fingers(self,fruit,stage,width,contact=False,duration=2.):
        start=time.monotonic(); q=self.read(FINGERS); target=np.full(2,width/2)
        err=self.send(self.grip,FINGERS,joint_path(q,target,duration),contact=contact); self.record(fruit,stage,start,'','settled_not_verified' if contact else 'reached')
    def confirm_lift(self):
        # Only the console reader runs in a worker. ROS callbacks stay on the main thread.
        answers=Queue(maxsize=1)
        def read_answer():
            try:
                answers.put(input('Observe Gazebo: fruit lifted with gripper? [y/N] ').strip().lower())
            except (EOFError, OSError):
                answers.put('')
        Thread(target=read_answer, daemon=True).start()
        while rclpy.ok():
            self.spin()
            if time.monotonic()-self.received>3:
                raise RuntimeError('Joint feedback stopped during grasp confirmation')
            try:
                answer=answers.get_nowait()
            except Empty:
                continue
            if answer!='y':
                raise RuntimeError('Grasp not confirmed; stopping with no automatic release')
            # Require a new feedback callback after confirmation before planning transfer.
            previous=self.received
            deadline=time.monotonic()+3
            while rclpy.ok() and time.monotonic()<deadline:
                self.spin()
                if self.received>previous:
                    return
            raise RuntimeError('No fresh joint feedback after grasp confirmation')
        raise RuntimeError('ROS shutdown during grasp confirmation')
    def pick_targets(self, fruit, center=None, yaw=0.):
        grasp = self.grasps[fruit]
        layout = self.layout[fruit]
        pick = np.array(layout['pick'], dtype=float)
        pre_pick = np.array(layout['pre_pick'], dtype=float)
        if center is not None:
            pick[:] = center
            # The V2.2 approach used a spawn pose 1 mm above the settled surface.
            pick[2] += .001
        offset = np.array(grasp.get('tcp_xy_offset_m', [0., 0.]))
        c, s = np.cos(yaw), np.sin(yaw)
        pick[:2] += np.array([[c,-s],[s,c]]) @ offset
        pre_pick[:2] = pick[:2]
        if center is not None:
            pre_pick[2] = pick[2]+layout['pre_pick'][2]-layout['pick'][2]
        pick[2] += grasp['tcp_z_offset_m']
        return pick, pre_pick

    def physical_pick(self, fruit, center=None, yaw=0.):
        grasp = self.grasps[fruit]
        pick, pre_pick = self.pick_targets(fruit, center, yaw)
        self.fingers(fruit, 'open', grasp['open_width_m'])
        self.move(fruit, 'pre_pick', pre_pick)
        self.move(fruit, 'descend', pick, vertical=True)
        self.fingers(fruit, 'close', grasp['closed_width_m'], contact=True,
                     duration=grasp['close_time_s'])
        self.move(fruit, 'lift', pre_pick, vertical=True)

    def pre_drop_target(self, fruit):
        return guard_j1_target(self.layout[fruit]['pre_drop'])

    def release_target(self, fruit):
        target = np.array(self.layout[fruit]['drop'], dtype=float)
        target[2] += self.grasps[fruit].get('drop_z_offset_m', 0.)
        return guard_j1_target(target)

    def run(self):
        self.ready(); selection=self.get_parameter('fruit').value; fruits=list(self.layout) if selection=='all' else [selection]
        if any(f not in self.layout for f in fruits): raise ValueError('fruit must be orange, pear, mango, apple, dragon_fruit or all')
        for f in fruits:
            d=self.layout[f]; self.move(f,'home',HOME,joint=True)
            self.physical_pick(f)
            if self.get_parameter('confirm_grasp').value:
                # Human observation, not a claim from finger feedback.
                self.confirm_lift()
                self.record(f,'grasp_check',time.monotonic(),'','operator_confirmed','yes')
            start = time.monotonic()
            self.wait_sim(self.grasps[f]['hold_command_s'])
            self.record(f, 'hold', start, '')
            opening = self.grasps[f]['open_width_m']
            pre_drop = self.pre_drop_target(f)
            self.move(f, 'transfer', pre_drop)
            self.move(f, 'lower', self.release_target(f), vertical=True)
            self.fingers(f, 'release', opening)
            self.move(f, 'retreat', pre_drop, vertical=True)
            self.move(f, 'home_end', HOME, joint=True)
        self.get_logger().info('Motion sequence complete; visually verify fruit in correct basket. CSV: '+str(self.logpath))
def main():
    rclpy.init(); node=Demo()
    try: node.run()
    except (Exception,KeyboardInterrupt) as e: node.get_logger().error(str(e)); node.get_logger().warning('Stopped issuing commands; current controller trajectory may finish. CSV: '+str(node.logpath))
    finally: node.file.close(); node.destroy_node(); rclpy.shutdown()
if __name__=='__main__': main()
