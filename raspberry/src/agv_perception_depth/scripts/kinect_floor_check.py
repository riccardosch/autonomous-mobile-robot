#!/usr/bin/env python3
"""Measure how the Kinect is really mounted, from the floor it sees. Read-only.

Put the robot still, facing 2-3 m of free floor, with the Kinect driver running, then:

    python3 kinect_floor_check.py                       # registered mode (agv_map3d)
    python3 kinect_floor_check.py --depth /kinect/depth/image_raw --info /kinect/depth/camera_info

It fits the floor plane in the lower half of a few depth images (RANSAC) and prints:
  - the camera height above the floor, its pitch (down = positive) and roll;
  - for the rows where a level camera at the model height would see the floor at
    0.6 / 0.9 / 1.3 / 2 / 3 m, the share of pixels with a depth reading.
Compare the height, pitch and roll with the Kinect pose in agv_description.
"""
import argparse
import math
import sys
import time

import numpy as np
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def fit_floor(points, rng, iterations=300, tolerance=0.015):
    """Best plane y = a*z + b*x + c (optical frame, y down) 7-16 cm below the camera."""
    best = None
    for _ in range(iterations):
        s = points[rng.choice(len(points), 3, replace=False)]
        try:
            a, b, c = np.linalg.solve(np.c_[s[:, 2], s[:, 0], np.ones(3)], s[:, 1])
        except np.linalg.LinAlgError:
            continue
        if not (0.07 < c < 0.16) or abs(a) > 0.5 or abs(b) > 0.15:
            continue
        inliers = np.abs(points[:, 1] - (a * points[:, 2] + b * points[:, 0] + c)) < tolerance
        if best is None or inliers.sum() > best[3].sum():
            best = (a, b, c, inliers)
    return best


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--depth', default='/kinect/depth_registered/image_raw')
    ap.add_argument('--info', default='/kinect/rgb/camera_info')
    ap.add_argument('--model-height', type=float, default=0.105, help='camera height in the robot model [m]')
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node('kinect_floor_check')
    images, info = [], {}
    node.create_subscription(Image, args.depth, images.append, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, args.info, lambda m: info.setdefault('k', m.k),
                             QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE))
    start = time.time()
    while time.time() - start < 8 and (len(images) < 15 or 'k' not in info):
        rclpy.spin_once(node, timeout_sec=0.1)
    if not images or 'k' not in info:
        sys.exit('no depth image or camera_info: is the driver running (and streaming depth)?')
    fx, cx, fy, cy = info['k'][0], info['k'][2], info['k'][4], info['k'][5]

    clouds = []
    for m in images[-10:]:
        d = np.frombuffer(m.data, np.uint16).reshape(m.height, m.width).astype(np.float32) / 1000.0
        v, u = np.mgrid[0:m.height, 0:m.width]
        ok = (d > 0.4) & (d < 4.0) & (v > m.height * 0.45)
        z = d[ok]
        clouds.append(np.c_[(u[ok] - cx) * z / fx, (v[ok] - cy) * z / fy, z])
    points = np.concatenate(clouds)[::7]

    last = np.frombuffer(images[-1].data, np.uint16).reshape(images[-1].height, -1)
    print('depth readings where a level camera at %.3f m would see the floor:' % args.model_height)
    for dist in (0.6, 0.9, 1.3, 2.0, 3.0):
        row = int(cy + fy * args.model_height / dist)
        if row < last.shape[0]:
            print('  %.1f m (row %d): %3.0f%%' % (dist, row, 100 * (last[row] > 0).mean()))

    best = fit_floor(points, np.random.default_rng(0)) if len(points) > 3 else None
    if best is None or best[3].sum() < 500:
        print('floor plane: NOT found')
        return
    a, b, c, inliers = best
    floor = points[inliers]
    print('floor plane: %d points, seen from %.2f to %.2f m' %
          (inliers.sum(), np.percentile(floor[:, 2], 2), np.percentile(floor[:, 2], 98)))
    print('camera: %.3f m above the floor, pitch %+.1f deg (down = +), roll %+.1f deg' %
          (c * math.cos(math.atan(a)), -math.degrees(math.atan(a)), math.degrees(math.atan(b))))


if __name__ == '__main__':
    main()
