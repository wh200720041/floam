#!/usr/bin/env python3
"""KITTI odometry metric (same definition as the official devkit evaluate_odometry.cpp).

Usage: eval_kitti.py <seq_dir> <estimated_poses.txt>
<seq_dir> holds poses.txt (ground truth, cam0 frame) and calib.txt (written by fetch_kitti.py).
The estimate is in the Velodyne frame of the first scan and is converted with Tr = R_rect_00 [R|T].
Prints the average translational error (%) and rotational error (deg/100 m) over all sub-sequences
of 100, 200, ..., 800 m, as in the KITTI benchmark table.
"""
import os
import sys

import numpy as np

LENGTHS = (100, 200, 300, 400, 500, 600, 700, 800)


def load_poses(path):
    rows = np.loadtxt(path).reshape(-1, 12)
    out = np.tile(np.eye(4), (len(rows), 1, 1))
    out[:, :3, :] = rows.reshape(-1, 3, 4)
    return out


def load_tr(path):
    vals = {}
    with open(path) as f:
        for line in f:
            k, v = line.split(":", 1)
            vals[k.strip()] = np.array([float(x) for x in v.split()])
    tr = np.eye(4)
    tr[:3, :3] = vals["R"].reshape(3, 3)
    tr[:3, 3] = vals["T"]
    rect = np.eye(4)
    rect[:3, :3] = vals["R_rect_00"].reshape(3, 3)
    return rect @ tr


def rot_err(T):
    d = 0.5 * (np.trace(T[:3, :3]) - 1.0)
    return np.arccos(np.clip(d, -1.0, 1.0))


def evaluate(gt, est):
    dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(gt[:, :3, 3], axis=0), axis=1))])
    errs = []
    for first in range(0, len(gt), 10):  # step size 10 frames, as in the devkit
        for length in LENGTHS:
            idx = np.nonzero(dist > dist[first] + length)[0]
            if len(idx) == 0:
                continue
            last = idx[0]
            d_gt = np.linalg.inv(gt[first]) @ gt[last]
            d_est = np.linalg.inv(est[first]) @ est[last]
            e = np.linalg.inv(d_est) @ d_gt
            errs.append((length, np.linalg.norm(e[:3, 3]) / length, rot_err(e) / length))
    return errs, dist[-1]


def main():
    seq_dir, est_path = sys.argv[1], sys.argv[2]
    gt = load_poses(os.path.join(seq_dir, "poses.txt"))
    est_velo = load_poses(est_path)
    n = min(len(gt), len(est_velo))
    gt, est_velo = gt[:n], est_velo[:n]
    tr = load_tr(os.path.join(seq_dir, "calib.txt"))
    est = np.array([tr @ T @ np.linalg.inv(tr) for T in est_velo])
    errs, total = evaluate(gt, est)
    end_err = np.linalg.norm(est[-1, :3, 3] - gt[-1, :3, 3])
    print("[eval] frames=%d path_length=%.1f m end_point_error=%.2f m (%.2f%% of path)"
          % (n, total, end_err, 100 * end_err / max(total, 1e-9)))
    if not errs:
        print("[eval] sequence shorter than 100 m: no KITTI sub-sequences")
        return 1
    e = np.array(errs)
    for length in LENGTHS:
        sel = e[e[:, 0] == length]
        if len(sel):
            print("[eval]   %3d m: %4d segments  t_err=%.2f %%  r_err=%.4f deg/100m"
                  % (length, len(sel), 100 * sel[:, 1].mean(), np.degrees(sel[:, 2].mean()) * 100))
    t_err, r_err = 100 * e[:, 1].mean(), np.degrees(e[:, 2].mean()) * 100
    print("[eval] KITTI translational error %.2f %%, rotational error %.4f deg/100m (%d segments)"
          % (t_err, r_err, len(e)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
