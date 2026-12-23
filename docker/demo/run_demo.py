#!/usr/bin/env python3
"""Headless CURL-MAP run on KITTI scans: odometry, map, reconstructions, comparison with the paper.

Starts the authors' nodes as their launch files do, without rviz: the KITTI publisher and the ground
segmentation (patchworkpp) and odometry_node (curl_slam). When all the scans are processed, odometry_node
gets SIGINT and saves its map, and map_generation_node reconstructs point clouds from it.

Without --kitti the 21 scans in example_data (start of KITTI 05) are used.
"""
import argparse
import glob
import os
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import numpy as np

import kitti_eval

REPO = "/home/user/catkin_ws/src/CURL-MAP"
PARAMS = "/home/user/catkin_ws/src/patchwork-plusplus-ros-modified/config/params.yaml"
CONFIG = {"slow": "config.yaml", "fast": "config_fast.yaml", "f2f": "config.yaml"}
# Table I of the paper, translation (%) / rotation (deg/100 m)
TABLE_1 = {
    "slow": {"00": (1.8, 0.7), "02": (2.5, 0.9), "03": (1.4, 1.0), "04": (2.3, 1.0), "05": (1.4, 0.7),
             "06": (0.9, 0.5), "07": (0.9, 0.6), "08": (1.9, 0.8), "09": (2.2, 0.9), "10": (3.1, 1.1)},
    "fast": {"00": (1.7, 0.7), "02": (4.4, 1.5), "03": (1.4, 1.0), "04": (2.4, 1.0), "05": (1.4, 0.7),
             "06": (0.9, 0.5), "07": (0.8, 0.5), "08": (1.7, 0.7), "09": (2.6, 0.9), "10": (3.1, 1.2)},
    "f2f": {"00": (2.6, 1.0), "02": (3.0, 1.1), "03": (1.6, 1.4), "04": (3.0, 1.4), "05": (1.8, 0.8),
            "06": (1.3, 0.6), "07": (1.5, 1.0), "08": (2.3, 1.2), "09": (2.9, 1.0), "10": (5.7, 2.9)},
}
# Distance between the LiDAR poses of scans 0 and 20 of KITTI 05, from the KITTI ground truth.
BUNDLED_DISTANCE = 12.566


def say(text):
    print("[demo] " + text, flush=True)


def write_config(mode, results, target):
    """Copy the authors' configuration, changing only the output folder (and the switch for f2f)."""
    with open(os.path.join(REPO, "config", CONFIG[mode]), encoding="utf-8") as source:
        text = source.read()
    text, count = re.subn(r'(\n  results_dir: )"[^"]*"', lambda m: '%s"%s"' % (m.group(1), results), text)
    if count != 1:
        raise RuntimeError("results_dir not found in the configuration")
    if mode == "f2f":
        text = text.replace("is_frame_to_frame: false", "is_frame_to_frame: true")
    with open(target, "w", encoding="utf-8") as copy:
        copy.write(text)


def start(command, log):
    return subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(process, how=signal.SIGTERM, seconds=20):
    if process.poll() is None:
        os.killpg(process.pid, how)
        try:
            process.wait(seconds)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def log_has(filename, text):
    with open(filename, encoding="utf-8", errors="replace") as lines:
        return text in lines.read()


def wait_for(condition, seconds, what):
    end = time.time() + seconds
    while not condition():
        if time.time() > end:
            raise RuntimeError("timeout: " + what)
        time.sleep(1.0)


def odometry(args, config, out, scans):
    """Run the three nodes on all the scans; returns the trajectory folder."""
    trajectory = os.path.join(out, "KITTI_trajectory_" + args.seq)
    odom_log = os.path.join(out, "odometry_node.log")
    node = os.path.join("/home/user/catkin_ws/devel/lib", "curl_slam/odometry_node")
    patchwork = "/home/user/catkin_ws/devel/lib/patchworkpp/"
    running = []
    with open(odom_log, "w", encoding="utf-8") as olog, \
            open(os.path.join(out, "patchwork.log"), "w", encoding="utf-8") as plog, \
            open(os.path.join(out, "publisher.log"), "w", encoding="utf-8") as klog:
        try:
            tracker = start([node, config, args.seq], olog)
            running.append(tracker)
            wait_for(lambda: log_has(odom_log, "start add landmark thread"), 300, "odometry_node start")
            subprocess.run(["rosparam", "load", PARAMS, "/ground_segmentation"], check=True)
            subprocess.run(["rosparam", "set", "/ground_segmentation/cloud_topic", "/kitti_cloud"], check=True)
            for name, value in (("/data_dir", args.sequences), ("/kitti_hz", str(args.hz)), ("/scan_line", "64")):
                subprocess.run(["rosparam", "set", name, value], check=True)
            subprocess.run(["rosparam", "set", "/seq", "'%s'" % args.seq], check=True)
            running.append(start([patchwork + "demo", "__name:=ground_segmentation"], plog))
            time.sleep(3.0)
            begin = time.time()
            publisher = start([patchwork + "kitti_publisher_scan_line"], klog)
            running.append(publisher)
            done, last_change, reported = 0, time.time(), 0
            while done < scans:
                time.sleep(1.0)
                if tracker.poll() is not None:
                    raise RuntimeError("odometry_node stopped, exit code %s" % tracker.returncode)
                count = len(glob.glob(os.path.join(trajectory, "*_T_w_j.txt")))
                if count != done:
                    done, last_change = count, time.time()
                elif time.time() - last_change > 60 and publisher.poll() is not None:
                    break
                if done - reported >= 250:
                    reported = done
                    say("%d of %d scans, %.0f s" % (done, scans, time.time() - begin))
            say("%d of %d scans have a pose, %.0f s at %d Hz" % (done, scans, time.time() - begin, args.hz))
            time.sleep(3.0)
            os.kill(tracker.pid, signal.SIGINT)  # saves the map
            try:
                tracker.wait(1800)
            except subprocess.TimeoutExpired:
                say("odometry_node did not end after SIGINT")
        finally:
            for process in reversed(running):
                stop(process)
    return trajectory


def reconstruct(config, seq, out, omega, degree):
    """map_generation_node, headless: load the map, save map.txt and the whole cloud, exit."""
    folder = os.path.join(out, "KITTI_map_" + seq)
    node = "/home/user/catkin_ws/devel/lib/curl_slam/map_generation_node"
    switches = ["_is_shown_in_open3d:=false", "_is_calculate_normals_open3d:=false", "_is_start_saving:=true",
                "_is_save_final_map:=true", "_is_save_whole_points:=true", "_radius:=1.0"]
    subprocess.run(["rosparam", "delete", "/map_generation_node"], check=False,
                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    with open(os.path.join(out, "map_generation_w%d.log" % omega), "w", encoding="utf-8") as log:
        subprocess.run([node, config, seq, "_w:=%d" % omega, "_degree:=%d" % degree] + switches,
                       stdout=log, stderr=subprocess.STDOUT, timeout=7200, check=False)
    cloud = os.path.join(folder, "whole_map_points.txt")
    with open(cloud, "rb") as lines:
        points = sum(1 for _ in lines)
    size = os.path.getsize(cloud)
    os.remove(cloud)
    return points, size, os.path.join(folder, "map.txt")


def single_precision_size(filename):
    """Size of an ASCII map with 9 significant digits (float), and its number of patches."""
    size, patches = 0, 0
    with open(filename, encoding="ascii") as lines:
        for line in lines:
            if line.startswith("#"):
                size += len(line)
                patches += line.startswith("# T_w_obj")
            else:
                size += len(" ".join("%.9g" % float(v) for v in line.split())) + 1
    return size, patches


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--kitti", help="folder with sequences/<seq>/velodyne and poses/<seq>.txt")
    parser.add_argument("--seq", default="05")
    parser.add_argument("--mode", choices=sorted(CONFIG), default="slow")
    parser.add_argument("--hz", type=int, default=10, help="scans per second (the authors' value is 10)")
    parser.add_argument("--omega", type=int, nargs="*", default=[2, 20])
    parser.add_argument("--no-map", action="store_true", help="odometry only")
    args = parser.parse_args()
    args.sequences = os.path.join(args.kitti, "sequences") if args.kitti else REPO + "/example_data/kitti/sequences"
    scans = len(glob.glob(os.path.join(args.sequences, args.seq, "velodyne", "*.bin")))
    base = os.environ.get("OUT_DIR") or tempfile.mkdtemp(prefix="curl_map_")
    out = os.path.join(base, "%s_%s" % (args.seq, args.mode))
    if os.path.exists(out):
        shutil.rmtree(out)
    os.makedirs(out)
    os.environ.setdefault("ROS_LOG_DIR", os.path.join(out, "ros"))
    config = os.path.join(out, "config.yaml")
    write_config(args.mode, out, config)
    say("KITTI %s, %d scans, %s (%s), results in %s" % (args.seq, scans, args.mode, CONFIG[args.mode], out))

    checks = []
    with open(os.path.join(out, "roscore.log"), "w", encoding="utf-8") as rlog:
        core = start(["roscore"], rlog)
        try:
            wait_for(lambda: subprocess.run(["rosparam", "list"], stdout=subprocess.DEVNULL,
                                            stderr=subprocess.DEVNULL, check=False).returncode == 0, 60, "roscore")
            trajectory = odometry(args, config, out, scans)
            poses = kitti_eval.load_trajectory(trajectory)
            checks.append(("a pose for every scan", len(poses) == scans))
            if args.kitti:
                truth = os.path.join(args.kitti, "poses", args.seq + ".txt")
                calib = os.path.join(args.kitti, "sequences", args.seq, "calib.txt")
                if checks[0][1]:
                    t_err, r_err, count = kitti_eval.evaluate(trajectory, truth, calib)
                    line = "KITTI error: %.2f %% / %.2f deg per 100 m (%d sub-sequences)" % (t_err, r_err, count)
                    paper = TABLE_1[args.mode].get(args.seq)
                    if paper:
                        line += "; Table I: %.1f / %.1f" % paper
                        checks.append(("Table I", abs(t_err - paper[0]) <= max(0.3, 0.2 * paper[0])
                                       and abs(r_err - paper[1]) <= 0.2))
                    say(line)
            else:
                moved = np.linalg.norm(np.linalg.inv(poses[0])[:3, :3] @ (poses[-1][:3, 3] - poses[0][:3, 3]))
                say("distance from the first to the last scan: %.3f m, KITTI ground truth %.3f m"
                    % (moved, BUNDLED_DISTANCE))
                checks.append(("distance within 5 %", abs(moved / BUNDLED_DISTANCE - 1.0) <= 0.05))
            if not args.no_map and args.mode != "f2f":
                degree = 5 if args.mode == "fast" else 10
                clouds = []
                for omega in args.omega:
                    points, size, map_file = reconstruct(config, args.seq, out, omega, degree)
                    clouds.append(points)
                    say("reconstruction, omega %d: %d points, %.2f MB ASCII" % (omega, points, size / 1e6))
                size, patches = single_precision_size(map_file)
                say("CURL map: %d patches, %.2f MB ASCII as saved (double), %.2f MB with single precision"
                    % (patches, os.path.getsize(map_file) / 1e6, size / 1e6))
                checks.append(("one map, denser clouds with omega",
                               patches > 0 and clouds[0] > 0 and clouds == sorted(set(clouds))))
        finally:
            stop(core, signal.SIGINT)
    for name, passed in checks:
        say("%-36s %s" % (name, "ok" if passed else "NOT MET"))
    passed = all(ok for _, ok in checks)
    say("RESULT: " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
