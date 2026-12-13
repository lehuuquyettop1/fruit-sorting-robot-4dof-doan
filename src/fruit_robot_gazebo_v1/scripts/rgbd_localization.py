"""Registered RGB-D processing for the overhead Fortress camera."""
from collections import OrderedDict
from dataclasses import dataclass
import math
import time

import numpy as np
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from tf2_ros import Buffer, TransformListener
from rclpy.time import Time

CLASSES = ('orange', 'pear', 'mango', 'apple', 'dragon_fruit')
RADIUS = dict(zip(CLASSES, (.0325, .0325, .033, .035, .0375)))
TABLE_Z = .100
OPTICAL_FRAME = 'fruit_camera_optical'


def timestamp(message):
    return message.header.stamp.sec * 10**9 + message.header.stamp.nanosec


def rotation(quaternion):
    x, y, z, w = quaternion.x, quaternion.y, quaternion.z, quaternion.w
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


@dataclass
class Frame:
    stamp_ns: int
    skew_ms: float
    bgr: np.ndarray
    depth: np.ndarray
    k: tuple
    rotation: np.ndarray
    translation: np.ndarray


class Rgbd:
    def __init__(self, node):
        self.node = node
        self.buffers = {kind: OrderedDict() for kind in ('rgb','depth','info')}
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, node, spin_thread=False)
        self.subscriptions = []
        for kind, suffix, msg in (('rgb','image',Image), ('depth','depth_image',Image),
                                  ('info','camera_info',CameraInfo)):
            self.subscriptions.append(node.create_subscription(
                msg, f'/fruit_camera/{suffix}', lambda m, k=kind: self.receive(k,m),
                qos_profile_sensor_data))

    def receive(self, kind, message):
        queue = self.buffers[kind]
        queue[timestamp(message)] = message
        while len(queue) > 10:
            queue.popitem(last=False)

    def latest(self, after_ns=0):
        infos, depths = self.buffers['info'], self.buffers['depth']
        if not infos or not depths or not self.tf.can_transform('base_link', OPTICAL_FRAME, Time()):
            return None
        for stamp, rgb in reversed(self.buffers['rgb'].items()):
            if stamp <= after_ns:
                break
            depth_stamp = min(depths, key=lambda s: abs(s-stamp))
            info_stamp = min(infos, key=lambda s: abs(s-stamp))
            skew = max(stamp, depth_stamp, info_stamp)-min(stamp, depth_stamp, info_stamp)
            if skew > 12_000_000:
                continue
            depth, info = depths[depth_stamp], infos[info_stamp]
            if (rgb.height != depth.height or rgb.width != depth.width
                    or rgb.header.frame_id != depth.header.frame_id
                    or info.header.frame_id != rgb.header.frame_id
                    or info.width != rgb.width or info.height != rgb.height
                    or max(abs(d) for d in info.d) > 1e-6
                    or min(info.k[0], info.k[4]) <= 0):
                continue
            if rgb.encoding not in ('rgb8', 'bgr8') or depth.encoding not in ('32FC1','16UC1'):
                raise RuntimeError(f'Unexpected RGB-D encodings: {rgb.encoding}, {depth.encoding}')
            color = np.ndarray((rgb.height, rgb.width, 3), dtype='u1',
                               buffer=rgb.data, strides=(rgb.step,3,1))
            if rgb.encoding == 'rgb8':
                color = color[:, :, ::-1]
            depth_size = 4 if depth.encoding == '32FC1' else 2
            endian = '>' if depth.is_bigendian else '<'
            dtype = np.dtype(endian + ('f4' if depth_size == 4 else 'u2'))
            measured = np.ndarray((depth.height,depth.width), dtype=dtype,
                                  buffer=depth.data, strides=(depth.step,depth_size))
            if depth_size == 2:
                measured = measured.astype(np.float32)*.001
            transform = self.tf.lookup_transform('base_link', OPTICAL_FRAME, Time()).transform
            t = transform.translation
            return Frame(stamp, skew/1e6, np.ascontiguousarray(color), measured.copy(),
                         (info.k[0], info.k[4], info.k[2], info.k[5]),
                         rotation(transform.rotation), np.array([t.x,t.y,t.z]))
        return None

    def wait(self, after_ns=0, seconds=12):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            self.node.spin()
            frame = self.latest(after_ns)
            if frame is not None:
                return frame
        raise RuntimeError('No fresh registered RGB/depth/CameraInfo triplet')


@dataclass
class Localized:
    center: np.ndarray
    yaw: float
    surface_rmse_m: float
    support: int


def point_cloud(frame, box):
    h,w = frame.depth.shape
    x1,y1,x2,y2 = box
    x1,x2 = max(0,int(x1)-3),min(w,math.ceil(x2)+3)
    y1,y2 = max(0,int(y1)-3),min(h,math.ceil(y2)+3)
    if x2-x1 < 8 or y2-y1 < 8:
        raise ValueError('Detection box too small')
    depth = frame.depth[y1:y2,x1:x2]
    iy,ix = np.nonzero(np.isfinite(depth) & (depth > .35) & (depth < .63))
    zs = depth[iy,ix]
    fx,fy,cx,cy = frame.k
    xyz = np.column_stack(((ix+x1+.5-cx)*zs/fx, (iy+y1+.5-cy)*zs/fy, zs))
    xyz = xyz @ frame.rotation.T + frame.translation
    return xyz[(xyz[:,2] > TABLE_Z+.007) & (xyz[:,2] < TABLE_Z+.092)]


def estimate_center(points, radius):
    """Ước lượng tâm 3D đơn giản từ đám mây điểm bề mặt trên, độ cao mặt bàn và bán kính danh định."""
    if len(points) < 80:
        raise ValueError('Insufficient fruit depth')
    cap = TABLE_Z + 2 * radius
    valid = points[points[:, 2] < cap + 0.008]
    if len(valid) < 80:
        raise ValueError('Insufficient valid fruit depth')
    z_top = float(np.quantile(valid[:, 2], 0.98))
    if abs(z_top - cap) > 0.015:
        raise ValueError('Unexpected depth profile or partial occlusion')
    # Lấy vùng điểm gần đỉnh quả nhất để xác định tọa độ ngang (Cx, Cy) bằng trung vị chống nhiễu.
    top_pts = valid[valid[:, 2] >= z_top - 0.012]
    if len(top_pts) < 20:
        thresh = float(np.quantile(valid[:, 2], 0.75))
        top_pts = valid[valid[:, 2] >= thresh]
    cx = float(np.median(top_pts[:, 0]))
    cy = float(np.median(top_pts[:, 1]))
    cz = TABLE_Z + radius
    center = np.array([cx, cy, cz], dtype=float)
    spread = float(np.std(np.linalg.norm(top_pts - center, axis=1) - radius))
    return center, spread, int(len(top_pts))


def localize(frame, box, fruit):
    cloud = point_cloud(frame, box)
    r = RADIUS[fruit]
    center, spread, support = estimate_center(cloud, r)
    yaw = 0.0
    # Với quả xoài (có phần kéo dài nằm ngang), ước lượng hướng bằng atan2 của điểm phụ ngoài thân chính.
    if fruit == 'mango':
        xy = cloud[:, :2] - center[:2]
        dist = np.linalg.norm(xy, axis=1)
        secondary = xy[(dist > r + 0.004) & (dist < 0.067)]
        if len(secondary) < 20:
            raise ValueError('Mango orientation is occluded')
        yaw = float(math.atan2(float(np.median(secondary[:, 1])), float(np.median(secondary[:, 0]))))
    return Localized(center, yaw, spread, support)
