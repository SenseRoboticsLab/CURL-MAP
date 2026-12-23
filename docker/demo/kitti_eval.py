#!/usr/bin/env python3
"""KITTI odometry error (translation in %, rotation in deg/100 m) of a CURL-MAP trajectory.

Same definition as the KITTI odometry development kit, which is what Table I of the paper reports:
sub-sequences of 100, 200, ..., 800 m, starting at every 10th frame, averaged over all of them.
"""
import argparse
import glob
import os

import numpy as np

LENGTHS = range(100, 900, 100)
STEP = 10


def homogeneous(rows):
    """(N, 12) or (N, 3, 4) array to (N, 4, 4)."""
    rows = np.asarray(rows, dtype=float).reshape(-1, 3, 4)
    poses = np.tile(np.eye(4), (len(rows), 1, 1))
    poses[:, :3, :] = rows
    return poses


def load_calib(filename):
    """Transform from the LiDAR frame to the camera frame of the ground truth."""
    with open(filename, encoding="ascii") as lines:
        for line in lines:
            if line.startswith("Tr"):
                return homogeneous([float(v) for v in line.split()[1:]])[0]
    raise ValueError("no Tr in " + filename)


def load_trajectory(folder):
    """Poses written by odometry_node: <frame>_T_w_j.txt, one 4x4 matrix per scan."""
    files = glob.glob(os.path.join(folder, "*_T_w_j.txt"))
    files.sort(key=lambda name: int(os.path.basename(name).split("_")[0]))
    return np.array([np.loadtxt(name).reshape(4, 4) for name in files])


def rotation_angle(matrix):
    return np.arccos(np.clip((np.trace(matrix[:3, :3]) - 1.0) / 2.0, -1.0, 1.0))


def kitti_errors(truth, estimate):
    """Mean translation error (%) and rotation error (deg/100 m), and the number of sub-sequences."""
    steps = np.linalg.norm(np.diff(truth[:, :3, 3], axis=0), axis=1)
    dist = np.concatenate([[0.0], np.cumsum(steps)])
    t_err, r_err = [], []
    for first in range(0, len(truth), STEP):
        for length in LENGTHS:
            last = int(np.searchsorted(dist, dist[first] + length, side="right"))
            if last >= len(truth):
                continue
            d_true = np.linalg.inv(truth[first]) @ truth[last]
            d_est = np.linalg.inv(estimate[first]) @ estimate[last]
            error = np.linalg.inv(d_est) @ d_true
            t_err.append(np.linalg.norm(error[:3, 3]) / length)
            r_err.append(rotation_angle(error) / length)
    if not t_err:
        return float("nan"), float("nan"), 0
    return 100.0 * np.mean(t_err), 100.0 * np.degrees(np.mean(r_err)), len(t_err)


def evaluate(trajectory_dir, poses_file, calib_file):
    lidar = load_trajectory(trajectory_dir)
    truth = homogeneous(np.loadtxt(poses_file))
    if len(lidar) != len(truth):
        raise ValueError("%d estimated poses, %d in the ground truth" % (len(lidar), len(truth)))
    calib = load_calib(calib_file)
    return kitti_errors(truth, calib @ lidar @ np.linalg.inv(calib))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("trajectory", help="folder KITTI_trajectory_<seq>")
    parser.add_argument("poses", help="KITTI ground truth, poses/<seq>.txt")
    parser.add_argument("calib", help="KITTI calibration, sequences/<seq>/calib.txt")
    args = parser.parse_args()
    print("translation %.3f %%, rotation %.3f deg/100 m, %d sub-sequences"
          % evaluate(args.trajectory, args.poses, args.calib))
