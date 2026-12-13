#!/usr/bin/env python3
"""Overhead RGB-D detections drive physical fruit sorting without Gazebo truth input."""
import csv
from dataclasses import dataclass
import json
import os
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from sensor_msgs.msg import Image
from std_msgs.msg import String

from kinematics import forward, inverse, top_down
from rgbd_localization import CLASSES, RADIUS, Rgbd, localize
from sorting_auto import ARM, FINGERS, HOME, Demo

HOME_XY = forward(HOME)[:2, 3]
TABLE_XYZ_BOUNDS = ((.205,.475),(-.175,.175),(.100,.194))


def source_roi(frame):
    # Project the working volume. Baskets and the Home arm remain outside it.
    from itertools import product
    volume = np.array(list(product(*TABLE_XYZ_BOUNDS)))
    optical = (volume-frame.translation) @ frame.rotation
    fx,fy,cx,cy = frame.k
    pixels = optical[:,:2]/optical[:,2,None]*[fx,fy]+[cx,cy]
    return pixels.min(axis=0),pixels.max(axis=0)

DETECTION_FIELDS = ('scan','sim_s','fruit','confidence','x1','y1','x2','y2',
                    'x_m','y_m','z_m','yaw_rad','depth_rmse_mm','depth_support',
                    'sync_skew_ms','inference_ms','status')


@dataclass
class Candidate:
    fruit: str
    confidence: float
    center: np.ndarray
    yaw: float


class GraspFailed(RuntimeError):
    pass


class AISort(Demo):
    def __init__(self):
        super().__init__()
        self.declare_parameter('weights', '')
        self.declare_parameter('device', 'cpu')
        self.declare_parameter('output', 'ai_run')
        self.declare_parameter('count', 5)
        self.output = Path(self.get_parameter('output').value)
        self.output.mkdir(parents=True,exist_ok=True)
        cache = str(self.output / 'runtime_cache')
        for env in ('XDG_CACHE_HOME','YOLO_CONFIG_DIR','MPLCONFIGDIR'):
            os.environ.setdefault(env, cache)
        os.environ.setdefault('YOLO_AUTOINSTALL','false')
        import torch
        from ultralytics import YOLO

        torch.set_num_threads(2)
        path = Path(self.get_parameter('weights').value)
        if not path.is_file():
            raise RuntimeError('Trained YOLO weights are required')
        self.detector = YOLO(path)
        if tuple(self.detector.names[i] for i in range(len(self.detector.names))) != CLASSES:
            raise RuntimeError('Weight classes differ from the configured fruit classes')
        self.camera = Rgbd(self)
        self.device = self.get_parameter('device').value
        self.goal = self.get_parameter('count').value
        self.index = 0
        self.attempt = 0
        self.current = ''
        self.phase_pub = self.create_publisher(String,'/ai_sort/phase',50)
        self.annotated_pub = self.create_publisher(Image,'/ai_sort/annotated_image',5)
        self.phases = (self.output/'phases.csv').open('w',newline='')
        self.phase_csv = csv.writer(self.phases)
        self.phase_csv.writerow(['sim_s','wall_s','attempt','fruit','phase','detail'])
        self.detections = (self.output/'detections.csv').open('w',newline='')
        self.detection_writer = csv.DictWriter(self.detections,fieldnames=DETECTION_FIELDS)
        self.detection_writer.writeheader()
        self.completed = []
        self.failures = {}

    def phase(self, name, detail=''):
        sim = self.sim_seconds()
        item = dict(sim_s=sim, attempt=self.attempt, fruit=self.current, phase=name, detail=detail)
        self.phase_csv.writerow([sim,time.monotonic(),self.attempt,self.current,name,detail])
        self.phases.flush()
        self.phase_pub.publish(String(data=json.dumps(item)))

    def fresh_feedback(self):
        previous = self.received
        deadline = time.monotonic()+8.
        while self.received <= previous and time.monotonic() < deadline:
            self.spin()
        if self.received <= previous:
            raise RuntimeError('No fresh joint feedback before motion')

    def move(self, fruit, stage, *args, **kwargs):
        self.fresh_feedback()
        self.phase(stage)
        super().move(fruit, stage, *args, **kwargs)

    def fingers(self, fruit, stage, *args, **kwargs):
        self.fresh_feedback()
        self.phase(stage)
        super().fingers(fruit, stage, *args, **kwargs)

    def scan(self):
        self.index += 1
        frame = self.camera.wait(int(self.sim_seconds()*1e9))
        start = time.perf_counter()
        prediction = self.detector.predict(frame.bgr, imgsz=416, conf=.34, iou=.5,
                                           agnostic_nms=True, max_det=12,
                                           device=self.device,verbose=False)[0]
        latency = (time.perf_counter()-start)*1000
        candidates = []
        roi_min,roi_max = source_roi(frame)
        annotated = frame.bgr.copy()
        palette = {'orange':(15,130,255),'pear':(40,200,110),'mango':(0,195,255),
                   'apple':(45,50,235),'dragon_fruit':(130,50,225)}
        for box, cid, conf in zip(prediction.boxes.xyxy.cpu().numpy(),
                                  prediction.boxes.cls.int().cpu().tolist(),
                                  prediction.boxes.conf.cpu().tolist()):
            fruit = CLASSES[cid]
            row = dict(zip(('x1','y1','x2','y2'),map(float,box)))
            row.update(scan=self.index,sim_s=frame.stamp_ns/1e9,fruit=fruit,confidence=conf,
                       sync_skew_ms=frame.skew_ms,inference_ms=latency)
            center_uv = (box[:2]+box[2:])*0.5
            if np.any(center_uv < roi_min) or np.any(center_uv > roi_max):
                row['status'] = 'outside_source_image_roi'
                self.detection_writer.writerow(row)
                continue
            xyz_lbl = ''
            try:
                loc = localize(frame,box,fruit)
                row.update(x_m=loc.center[0],y_m=loc.center[1],z_m=loc.center[2],yaw_rad=loc.yaw,
                           depth_rmse_mm=loc.surface_rmse_m*1000,depth_support=loc.support,
                           status='localized')
                xyz_lbl = f'({loc.center[0]*1000:.1f},{loc.center[1]*1000:.1f},{loc.center[2]*1000:.1f})mm'
                if any(np.linalg.norm(goal.center[:2]-loc.center[:2]) < .038 for goal in candidates):
                    row['status'] = 'duplicate'
                elif not (.225 < loc.center[0] < .44 and abs(loc.center[1]) < .146):
                    row['status'] = 'outside_work_surface'
                else:
                    candidates.append(Candidate(fruit,conf,loc.center,loc.yaw))
            except ValueError as error:
                row['status'] = str(error)
            self.detection_writer.writerow(row)
            x1,y1,x2,y2 = [int(round(v)) for v in box]
            col = palette.get(fruit,(255,255,0))
            cv2.rectangle(annotated,(x1,y1),(x2,y2),col,2)
            l1 = f'{fruit} {conf:.2f}'
            (tw1,th1),_ = cv2.getTextSize(l1,cv2.FONT_HERSHEY_SIMPLEX,0.45,1)
            (tw2,th2),_ = cv2.getTextSize(xyz_lbl,cv2.FONT_HERSHEY_SIMPLEX,0.36,1) if xyz_lbl else ((0,0),0)
            bw = max(tw1,tw2)+8
            bh = th1+(th2+5 if xyz_lbl else 0)+8
            ty = min(annotated.shape[0]-2,y2+bh+3) if fruit=='apple' else max(bh+2,y1-2)
            bx1 = max(2,min(annotated.shape[1]-bw-2,x1))
            cv2.rectangle(annotated,(bx1,ty-bh),(bx1+bw,ty),col,-1)
            cv2.putText(annotated,l1,(bx1+4,ty-bh+th1+3),cv2.FONT_HERSHEY_SIMPLEX,0.45,(255,255,255),1,cv2.LINE_AA)
            if xyz_lbl:
                cv2.putText(annotated,xyz_lbl,(bx1+4,ty-4),cv2.FONT_HERSHEY_SIMPLEX,0.36,(255,255,255),1,cv2.LINE_AA)
        if not len(prediction.boxes):
            self.detection_writer.writerow(dict(scan=self.index,sim_s=frame.stamp_ns/1e9,
                                      status='no_detection',inference_ms=latency))
        self.detections.flush()
        hud = f'FRUIT ROBOT V2.5 | Scan #{self.index} | Sorted: {len(self.completed)}/{self.goal} | YOLO: {latency:.1f} ms'
        cv2.rectangle(annotated,(0,0),(annotated.shape[1],24),(25,35,45),-1)
        cv2.putText(annotated,hud,(8,17),cv2.FONT_HERSHEY_SIMPLEX,0.46,(235,245,255),1,cv2.LINE_AA)
        img_msg = Image()
        img_msg.header.stamp = self.get_clock().now().to_msg()
        img_msg.header.frame_id = 'fruit_camera_optical'
        img_msg.height, img_msg.width = annotated.shape[:2]
        img_msg.encoding = 'bgr8'
        img_msg.step = annotated.shape[1]*3
        img_msg.data = annotated.tobytes()
        self.annotated_pub.publish(img_msg)
        if self.index in (1,self.goal+1):
            cv2.imwrite(str(self.output/f'camera_{self.index:02}.png'),annotated)
        return candidates

    def safe_candidate(self, candidate, others):
        if candidate.fruit == 'mango' and abs(candidate.yaw) > .35:
            return False
        pick, pre = self.pick_targets(candidate.fruit,candidate.center,candidate.yaw)
        if not (.115 < pick[2] < .163 and .21 < pre[2] < .29):
            return False
        theta = np.arctan2(pick[1],pick[0])
        radial = np.array([np.cos(theta),np.sin(theta)])
        tangential = np.array([-radial[1],radial[0]])
        gap = self.grasps[candidate.fruit]['open_width_m']/2+.006
        for other in others:
            if other is candidate:
                continue
            delta = other.center[:2]-pick[:2]
            radius = RADIUS[other.fruit]
            if abs(delta@radial) < radius+.017 and abs(delta@tangential) < radius+gap:
                return False
        return bool(inverse(top_down(*pick))) and bool(inverse(top_down(*pre)))

    def return_home(self, xy):
        high = [*xy,.29]
        self.move(self.current,'clearance',high,vertical=True)
        if np.linalg.norm(HOME_XY-np.array(xy)) > .004:
            self.move(self.current,'home_transit',[*HOME_XY,.29])
        self.move(self.current,'home',HOME,joint=True)

    def contact(self, fruit):
        q = self.read(FINGERS)
        target = self.grasps[fruit]['closed_width_m']/2
        return np.min(q-target) > .004 and abs(q[0]-q[1]) < .018

    def execute(self, chosen):
        fruit = chosen.fruit
        self.current = fruit
        self.attempt += 1
        self.phase('decision', json.dumps({'center':chosen.center.tolist(),'yaw':chosen.yaw}))
        profile = self.grasps[fruit]
        pick,pre = self.pick_targets(fruit,chosen.center,chosen.yaw)
        self.fingers(fruit,'open',profile['open_width_m'])
        self.move(fruit,'pre_pick',pre)
        self.move(fruit,'descend',pick,vertical=True)
        self.fingers(fruit,'close',profile['closed_width_m'],contact=True,
                     duration=profile['close_time_s'])
        if not self.contact(fruit):
            self.fingers(fruit,'recover_open',profile['open_width_m'])
            self.move(fruit,'recover_retreat',pre,vertical=True)
            self.return_home(pre[:2])
            raise GraspFailed('Finger preload signature absent at close')
        self.move(fruit,'lift',pre,vertical=True)
        self.phase('hold')
        self.wait_sim(profile['hold_command_s'])
        if not self.contact(fruit):
            self.fingers(fruit,'recover_open',profile['open_width_m'])
            self.return_home(pre[:2])
            raise GraspFailed('Finger preload signature lost after the lift')
        pre_drop = self.pre_drop_target(fruit)
        self.move(fruit,'transfer',pre_drop)
        self.move(fruit,'lower',self.release_target(fruit),vertical=True)
        self.fingers(fruit,'release',profile['open_width_m'])
        self.move(fruit,'retreat',pre_drop,vertical=True)
        self.return_home(pre_drop[:2])
        self.phase('released')

    def run_ai(self):
        start = time.perf_counter()
        self.detector.predict(np.zeros((480,640,3),dtype=np.uint8),imgsz=416,
                              device=self.device,verbose=False)
        warmup_ms = (time.perf_counter()-start)*1000
        self.ready()
        self.fresh_feedback()
        self.phase('model_warmup',f'{warmup_ms:.3f} ms')
        self.current = ''
        self.move('', 'initial_home', HOME, joint=True)
        self.wait_sim(.4)
        pending = None
        empty = 0
        while self.attempt < self.goal*3 and empty < 3:
            detections = self.scan()
            if pending is not None:
                remains = any(np.linalg.norm(p.center[:2]-pending.center[:2]) < .050
                              for p in detections)
                if not remains:
                    self.completed.append(pending)
                    self.phase('source_clear')
                else:
                    self.phase('source_occupied')
                    self.failures[pending.fruit] = self.failures.get(pending.fruit,0)+1
                pending = None
            if len(self.completed) >= self.goal:
                self.phase('complete')
                return
            safe = [p for p in detections
                    if self.failures.get(p.fruit,0)<2 and not any(
                        np.linalg.norm(p.center[:2]-q.center[:2])<.043 for q in self.completed)
                    and self.safe_candidate(p,detections)]
            if not safe:
                empty += 1
                self.wait_sim(.25)
                continue
            empty = 0
            chosen = max(safe,key=lambda p: p.confidence)
            try:
                self.execute(chosen)
                pending = chosen
            except GraspFailed as error:
                self.phase('retry',str(error))
                self.failures[chosen.fruit] = self.failures.get(chosen.fruit,0)+1
        raise RuntimeError(f'Sorting stopped after {len(self.completed)}/{self.goal} source picks')

    def close_logs(self):
        for stream in (self.phases,self.detections,self.file):
            stream.close()


def main():
    rclpy.init()
    node = None
    status = 1
    try:
        node = AISort()
        node.run_ai()
        status = 0
    except (RuntimeError,ValueError,KeyboardInterrupt) as error:
        if node:
            node.phase('failure',str(error))
            node.get_logger().error(str(error))
        else:
            print(error,flush=True)
    finally:
        if node:
            (node.output/'status.json').write_text(json.dumps({'exit_code':status,
                'source_picks':len(node.completed),'attempts':node.attempt})+'\n')
            node.close_logs()
            node.destroy_node()
        rclpy.try_shutdown()
    return status


if __name__ == '__main__':
    raise SystemExit(main())
