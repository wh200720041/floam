#!/usr/bin/env python3
"""Lock-step KITTI player for F-LOAM.

Publishes each <data_dir>/velodyne/NNNNNN.bin as sensor_msgs/PointCloud2 on /velodyne_points
(frame "velodyne", stamped with the KITTI timestamp), waits until floam_odom_estimation_node has
published the matching /odom message, and writes the estimated poses (3x4 row-major, Velodyne frame,
one line per scan, KITTI format) to <out_file>. Lock-step playback means no scan is dropped,
whatever the speed of the machine. Shuts the launch down when the sequence is finished.
"""
import glob
import os
import threading
import time

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header


def quat_to_rot(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class Player:
    def __init__(self):
        self.data_dir = rospy.get_param("~data_dir")
        self.out_file = rospy.get_param("~out_file")
        self.timeout = rospy.get_param("~timeout", 20.0)
        self.max_frames = rospy.get_param("~max_frames", 0)
        self.cond = threading.Condition()
        self.odom = {}
        self.pub = rospy.Publisher("/velodyne_points", PointCloud2, queue_size=5)
        rospy.Subscriber("/odom", Odometry, self.on_odom, queue_size=100)
        self.fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                       for i, n in enumerate(("x", "y", "z", "intensity"))]

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = np.eye(4)
        T[:3, :3] = quat_to_rot(q.x, q.y, q.z, q.w)
        T[:3, 3] = (p.x, p.y, p.z)
        with self.cond:
            self.odom[msg.header.stamp.to_nsec()] = T
            self.cond.notify_all()

    def cloud(self, path, stamp):
        pts = np.fromfile(path, dtype=np.float32).reshape(-1, 4)
        msg = PointCloud2(header=Header(stamp=stamp, frame_id="velodyne"), height=1, width=len(pts),
                          fields=self.fields, is_bigendian=False, point_step=16, row_step=16 * len(pts),
                          is_dense=True, data=pts.tobytes())
        return msg, len(pts)

    def run(self):
        scans = sorted(glob.glob(os.path.join(self.data_dir, "velodyne", "*.bin")))
        if self.max_frames > 0:
            scans = scans[:self.max_frames]
        rospy.loginfo("[demo] %d scans in %s", len(scans), self.data_dir)
        # wait for the F-LOAM nodes to subscribe
        deadline = time.time() + 30
        while self.pub.get_num_connections() == 0 and time.time() < deadline and not rospy.is_shutdown():
            time.sleep(0.1)
        time.sleep(1.0)
        poses, missing, t0 = [], 0, time.time()
        for i, path in enumerate(scans):
            stamp = rospy.Time.from_sec(1.0e6 + 0.1 * i)  # 10 Hz, as KITTI
            msg, npts = self.cloud(path, stamp)
            key = stamp.to_nsec()
            self.pub.publish(msg)
            with self.cond:
                ok = self.cond.wait_for(lambda k=key: k in self.odom or rospy.is_shutdown(), timeout=self.timeout)
            if not ok or key not in self.odom:
                missing += 1
                rospy.logwarn("[demo] no odometry for scan %d", i)
                poses.append(poses[-1] if poses else np.eye(4))
                continue
            poses.append(self.odom[key])
            if i % 50 == 0 or i == len(scans) - 1:
                t = poses[-1][:3, 3]
                rospy.loginfo("[demo] scan %d/%d (%d pts) pose x=%.2f y=%.2f z=%.2f", i + 1, len(scans), npts, *t)
        with open(self.out_file, "w") as f:
            for T in poses:
                f.write(" ".join("%.9e" % v for v in T[:3, :].reshape(-1)) + "\n")
        rospy.loginfo("[demo] %d scans, %d without odometry, %.1f s wall; poses -> %s",
                      len(scans), missing, time.time() - t0, self.out_file)
        rospy.signal_shutdown("sequence finished")


if __name__ == "__main__":
    rospy.init_node("kitti_player")
    Player().run()
