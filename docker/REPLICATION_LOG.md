---
venue: ICRA
year: 2024
repo: SenseRoboticsLab__CURL-MAP
url: https://github.com/SenseRoboticsLab/CURL-MAP
commit: "6bd2b1f"
paper: "CURL-MAP: Continuous Mapping and Positioning with CURL Representation"
languages: "C++"
ros: "ROS 1 Noetic"
upstream_docker: "CPU and GPU dockerfiles; not built in full (VTK, PCL and Open3D from source, hours at 3 jobs); the CPU file up to rosdep update (16 steps, with CMake from source) builds unmodified"
replication_files: "docker/Dockerfile.demo, docker/demo/entrypoint.sh, docker/demo/run_demo.py, docker/demo/kitti_eval.py"
base_image: "osrf/ros:noetic-desktop-full"
gpu_required: "no"
data: "21 KITTI 05 scans in the repository; KITTI odometry 00, 03, 04, 05, 07, 10 (public, no form); extra checks on Newer College 2020/2021"
demo: "authors' ROS nodes, headless: odometry and map on the 21 bundled scans, two reconstructions from one map; full KITTI sequences against Table I with the devkit metric"
run_command: "docker build -f docker/Dockerfile.demo -t curl-map:demo . && docker run --rm curl-map:demo"
result: partial
result_detail: "KITTI, F2M Slow, runs 1 / 2 (trans %) against Table I: 04 1.69 / 1.94 (2.3), 05 1.34 / 1.32 (1.4), 07 0.98 / 0.99 (0.9), 00 2.17 / 1.62 (1.8); run 2 meets the criterion on all four, run 1 only on 05 and 07 (04 better than the paper, 00 worse); F2M Fast crashed (segfault) in 2 of 13 runs; the map size of Fig. 1 and the reconstruction accuracy of Fig. 9 were not reproduced (data not complete)"
fixes: "no upstream file changed; own CPU Dockerfile with binary CMake and Open3D, Ubuntu's VTK and a reduced PCL; current ROS key and packages.ros.org; companion package patchworkpp pinned; headless runner and KITTI evaluation added"
image_size: "5.8 GB"
build_minutes: "27 (3 jobs)"
work_minutes: "190 (mostly waiting for runs)"
date: "2026-12-23"
---

## Summary

CURL-MAP does LiDAR odometry and mapping with a map of surface patches, each stored as spherical-harmonic coefficients.
The authors' nodes build and run on the CPU without a display. On six of the eleven KITTI sequences of Table I, the
main configuration (F2M Slow) gives errors close to the paper.

The result is partial for these reasons:

- The criterion written beforehand was met in the second run, not in the first. Results change from run to run, most on
  sequence 00 (2.17 % and 1.62 %; paper 1.8 %).
- The Fast configuration crashed in 2 of 13 runs.
- The map size of Fig. 1 and the reconstruction accuracy of Figs. 8 and 9 could not be tested on the paper's data.

## Repository

- `src/`, `lib/`, `include/`: package `curl_slam`; nodes `odometry_node` and `map_generation_node`.
- `config/config.yaml` is F2M Slow (beta 0.1, degree 10), `config/config_fast.yaml` is F2M Fast (0.05, 5);
  `is_frame_to_frame: true` gives F2F.
- `config/config_Newer_College.yaml` has seven keys that `load_config.h` does not read (for example
  `NEW_LANDMARK_GENERATION.max_new_added_landmarks`, now `max_new_added_landmarks_num`), and
  `launch/curl_slam_newer_college.launch` has the path of another computer.
- Ground segmentation and the KITTI publisher are in a second repository,
  SenseRoboticsLab/patchwork-plusplus-ros-modified (branch `docker_version`, pinned here at 0fdae95).
- `example_data/`: the scans 0 to 20 of KITTI 05 (three compared byte by byte with KITTI: identical).
- Only branch: master. Issue 1 (closed): docker build errors, fixed by the authors. Issue 2 (open): asks when CURL-SLAM
  will be released.

## Steps

1. **Criterion, written before the first run.** Table I, F2M Slow, translation and rotation error of the KITTI devkit
   (100 to 800 m, defined under the table). A sequence passes if the translation error is within the larger of 0.3 % and
   20 % of the paper's value, the rotation error is within 0.2 deg/100 m, and every scan has a pose. All judged sequences
   must pass. The rule is two-sided, so a much better value also misses it.
   - Planned: 00, 04, 05, 06, 07. Sequence 06 was dropped after the first 04 run, because our copy had only 596 of 1101 scans
     and the rest was over our download limit. Sequences 03 and 10 are reported beside the four.
2. **Image.** `docker/Dockerfile.demo` uses the library versions of the CPU dockerfile. The first build stopped because
   git was missing (libigl downloads GLFW); the next one passed.
3. **Evaluation check.** `kitti_eval.py` agrees with the KITTI metric of kiss-icp on perturbed trajectories
   (for example 4.1632 % / 2.3892 against 4.1632 % / 2.3904).
4. **Runs.** 3 CPUs, scans published at 10 Hz as in the authors' launch file. The tracker has an unlimited queue, but
   its input topics keep 10 messages: a computer that needs more than 0.1 s to cut a scan into patches loses scans (seen
   only with the sanitizers). In the completed runs no scan was lost.

## Result

**Table I, translation (%) / rotation (deg per 100 m).** Every completed run has a pose for every scan.

| Sequence | Slow, paper | Slow, run 1 | Slow, run 2 | Fast, paper | Fast, ours | F2F, paper | F2F, ours |
|---|---|---|---|---|---|---|---|
| 04 | 2.3 / 1.0 | 1.69 / 1.01 (missed: better) | 1.94 / 1.07 | 2.4 / 1.0 | 1.64 / 0.96 (missed: better) | 3.0 / 1.4 | 1.93 / 1.43 (missed: better) |
| 05 | 1.4 / 0.7 | 1.34 / 0.70 | 1.32 / 0.70 | 1.4 / 0.7 | crash; 1.35 / 0.71 | 1.8 / 0.8 | not run |
| 07 | 0.9 / 0.6 | 0.98 / 0.72 | 0.99 / 0.72 | 0.8 / 0.5 | 0.92 / 0.66 | 1.5 / 1.0 | 1.15 / 1.00 (missed: better) |
| 00 | 1.8 / 0.7 | 2.17 / 0.95 (missed) | 1.62 / 0.72 | 1.7 / 0.7 | not run | 2.6 / 1.0 | not run |
| 03 (beside) | 1.4 / 1.0 | 1.71 / 0.92 (missed by 0.01) | 1.61 / 0.92 | 1.4 / 1.0 | crash; 7 runs, 1.49 to 1.80 / 0.89 to 1.14 | 1.6 / 1.4 | 2.09 / 1.39 (missed) |
| 10 (beside) | 3.1 / 1.1 | 2.60 / 0.96 | not run | 3.1 / 1.2 | 4.00 / 1.33 (missed) | 5.7 / 2.9 | 3.38 / 1.66 (missed: better) |

Not run: 01, 02, 06, 08, 09.

**Patches.** Slow on 05: 128 paired and 13.0 new patches per scan. The paper gives averages of 130 and 13 for Slow
(Section IV-C), without naming the sequence; the runtime figure beside it (Fig. 12) is on 05. Fast on 05: 101 and 7.1 (paper: 100 and 6.5).

**Crash in Fast.** `odometry_node` ended with signal 11 on 05 (scan 246) and on 03 (scan 690). The same sequences then
completed under gdb and in six more runs of 03 with a backtrace library, so these two crashes have no backtrace. It did
not happen in the Slow and F2F runs.

**Crash, later check (2 CPUs, not part of the 13 runs).** A data race on the map was found, and it can crash the node:

- *Reading.* The tracking thread waits (`CurlTracking.cpp:676`) until the queues of new patches are empty. The
  add-landmark thread empties them (768-770) *before* it inserts the patches (775), so tracking can go on with the next
  scan during the insertion. The insertion and the overlap query hold `writelock`, but other reads of the map in the
  tracking thread do not: `operator[]` (186), `get_AABB` (480) and `get_AABB` in `new_landmark_add_judge`.
- *Thread sanitizer*, 21 bundled scans, Fast (14 processed): reports this overlap, a write in `MapAttributes::insert`
  called from the add-landmark thread against a read in `CurlTracking::run` (line 179). The sanitizer does not know
  OpenMP locks, so only accesses without any lock in the source are counted here.
- *Released code with `MALLOC_PERTURB_=165`* (glibc overwrites freed memory), full 03, Fast: 1 of 4 runs crashed, after
  scan 673. Backtrace: `generate_box_points` < `publish_query_map_bounding_box` < `run`, reading a box with no data
  (null pointer). The other three runs gave 3.27, 1.55 and 1.95 % (paper 1.4), a wider spread than before.
- *Same settings, with two print lines added*, one run each of 03 and 05, Fast: 05 crashed after scan 38. Backtrace:
  `aabb::Tree::getAABB` < `new_landmark_add_judge` < `run`. The address read was `a5a5a5a5a5a5a5a5`, the pattern of freed
  memory, and the hash table had 541 buckets, one of the sizes at which it is enlarged. This fits a read while the other
  thread replaced the table.
- *Address sanitizer*, 21 bundled scans and 209 scans of 03, Fast: no memory error (the race did not hit).

The first two crashes probably have the same cause, but this is not shown. The code is the same in Slow, so it could
crash too. The race may also explain part of the differences between runs (suspicion, not tested). No fix was tested.
Two more unlocked accesses were seen by reading only: `front()` of the queues at lines 723-724 and 764-766.

**Map.** One map file gives clouds of any density: 101067 points at omega 2 and 697943 at omega 5 on sequence 07.
Its map takes 106.7 MB as saved and 64.9 MB with single precision. Section IV-B of the paper (with Fig. 10,
Newer College) says single-precision ASCII, but the released code uses `double` and writes 17 digits. Fig. 1 (92.69 MB,
sequence 06) was not tested.

**Reconstruction accuracy (indicative, not the paper's data).** Fig. 9a gives 0.116 m (omega 2) and 0.109 m (omega 20)
on 3.5 loops of the Newer College long experiment; the caption does not name the statistic, and we read it as a mean.
We took the mean distance to the BLK360 map over points closer than 1 m.

| Input | Tracking | omega 2 / omega 20 |
|---|---|---|
| Long experiment, first loop, every 4th scan | lost (24.8 m RMSE) | not computed |
| quad_easy (2021, another sensor), all 1991 scans | drifts from about scan 650 (8.1 m RMSE) | 0.419 / 0.428 m, half of the points beyond 1 m |
| quad_easy, first 501 scans | good (0.12 m RMSE) | 0.153 / 0.142 m, 0.6 % beyond 1 m |

The limits set before the first two were 0.151 and 0.142 m: not met. The third was added after seeing the second, so it is
exploratory. The first input is our own subsample of a hand-held LiDAR and says nothing about the paper. On
quad_easy, the values of `config_Newer_College.yaml` moved into the current format did not prevent the drift (run stopped
at scan 1004).

**Bundled demo.** Two runs, both PASS: 21 of 21 poses, 12.50 m travelled against 12.57 m in the ground truth, and two clouds
from one map (4732 points at omega 2, 583477 at omega 20 in the last run, final image, default user).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SenseRoboticsLab__CURL-MAP.git
cd SenseRoboticsLab__CURL-MAP
docker build -f docker/Dockerfile.demo -t curl-map:demo .
docker run --rm curl-map:demo

# A KITTI sequence against Table I; <data> has sequences/07/velodyne, sequences/07/calib.txt and poses/07.txt
mkdir -p <out> && chmod 777 <out>
docker run --rm -v <data>:/kitti:ro -v <out>:/out -e OUT_DIR=/out \
  curl-map:demo python3 /opt/demo/run_demo.py --kitti /kitti --seq 07 --mode slow
```

`--mode fast` and `--mode f2f` select the other two columns; `--no-map` skips the reconstructions.

## Limitations / notes

- Open: sequence 06 for Fig. 1 needs about 1 GB more of KITTI. The 3.5 loops of Fig. 9 need about 14 GB from the dataset
  owners' Hugging Face page (no form, CC BY-NC-SA 4.0).
- Four other jobs shared the computer, so Fig. 12 (84.9 ms per scan) was not compared.
- Run-to-run differences: see the data race above. How much of them it explains was not measured.
- Both nodes end with "terminate called without an active exception" after saving their files. The output is complete.
- The upstream dockerfile runs `make -j$(nproc)` for CMake, whatever NUM_THREADS is.

## Reviewer note (2026-12-23)

- Result `partial` confirmed: the main configuration (F2M Slow) is close to Table I, but only one of its two runs meets the criterion, five of the eleven sequences were not run, the Fast configuration crashed twice, and Figs. 1 and 9 could not be tested on the paper's data.
- The KITTI errors of all completed runs (11 of F2M Slow, 11 of F2M Fast, 4 of F2F) were recomputed from the saved poses with a separate script (devkit definition, 100 to 800 m): identical to the table to the last digit shown, except one rotation error (04 Fast, 0.95 instead of 0.96).
- The two crashed runs are confirmed: 247 of 2761 poses on 05 and 691 of 801 on 03.
- The values of the paper were checked against Table I. The saved map file is written with 17 significant digits (`map.txt`, `CurlMapGeneration.cpp`), while Section IV-B of the paper speaks of single precision.
- The substitute tests on the Newer College data are indicative only and are not part of the result.
- The image of this branch was rebuilt from a clean checkout (31 minutes, 2 jobs, no cache) and the bundled demo passed:
  21 of 21 poses, 12.50 m against 12.57 m, 4910 points at omega 2 and 615615 at omega 20 from one map.
