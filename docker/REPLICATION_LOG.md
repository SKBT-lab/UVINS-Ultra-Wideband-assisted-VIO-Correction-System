---
venue: IROS
year: 2025
repo: SKBT-lab__UVINS-Ultra-Wideband-assisted-VIO-Correction-System
url: https://github.com/SKBT-lab/UVINS-Ultra-Wideband-assisted-VIO-Correction-System
commit: b8ee474
paper: Ultra-Wideband assisted Visual-Inertial Localization Correction System with Position-Unknown UWB Anchors
languages: C++
ros: ROS 1 Noetic
upstream_docker: "docker/Dockerfile is the one of VINS-Fusion (ROS Kinetic with OpenCV 3.3.1); this code asks for OpenCV 4"
replication_files: docker/Dockerfile.demo, docker/run_demo.py, docker/evaluate.py, docker/fetch_data.sh
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: "downloaded: the authors' UVINS_Dataset.bag (Google Drive, 874 MB, 49.5 s: D435i stereo, IMU, 3 UWB ranges, motion capture)"
demo: plays the authors' bag into the unchanged uvins_node with UWB and with UWB off (VIO alone), 5 runs each, and computes the ATE RMSE against the motion capture
run_command: "docker build -f docker/Dockerfile.demo -t uvins:demo . && docker/fetch_data.sh <data> && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro uvins:demo"
result: partial
result_detail: "authors' bag at 0.5x, 5+5 runs, all complete: median ATE RMSE (SE3) 0.103 m with UWB, 0.104 m VIO alone (not aligned 0.120 / 0.121 m); formal PASS by 1 mm, inside the 14 mm spread between runs, so no benefit of UWB shown; in an instrumented run about 0.05 % of each UWB correction was left after the VINS window solve; the released code uses fixed known anchors (the paper's unknown-anchor estimation is not in it); no public full text, so no comparison with the paper's numbers"
fixes: "ROS apt source snapshots.ros.org (403) -> packages.ros.org with current key; uwb messages generated before the rest (missing build dependency, the README's build order fails on a clean clone); output path /home/skbt/... replaced in a copy of the config; headless runner and evaluator added"
image_size: 5.11 GB
build_minutes: 5
work_minutes: 60
date: "2026-12-24"
---

## Summary

UVINS adds three UWB ranges to VINS-Fusion (stereo + IMU): an EKF and a small Ceres window compute a position correction `dP`, which is handed to the VINS estimator. The unchanged node was built on ROS Noetic and run on the authors' own bag, with UWB and without it, against the motion capture recorded in the same bag.

- The system runs on the whole bag, with every expected pose, and tracks it with an error of about 0.10 m.
- **UWB makes no clear difference on this bag:** median 0.103 m with it, 0.104 m without it (a second set: 0.101 and 0.104 m). The criterion fixed beforehand (UWB lower than VIO) is met by 1 mm, but runs of the same mode differ by up to 14 mm. The PASS of the demo is not evidence of an improvement.
- **Likely reason, measured in one instrumented run:** `dP` only changes the starting point of the VINS optimization, which then returns to its own solution. About 0.05 % of the correction was left.
- **The paper's main contribution is not in the released code:** the anchor positions are read from `config/uwb.yaml` and stay fixed. There is no anchor initialization or refinement.
- **No comparison with the paper's numbers:** no public full text was found.

Result `partial`.

## Repository

- `estimator/` (package `uvins`): VINS-Fusion plus `src/eliminator/UWB_eliminator.{h,cpp}` (range filter, time alignment, EKF, sliding-window correction) and `UWB_callback` in `src/rosNodeTest.cpp`.
- `uwb/`: range message, RViz path node, text logger. `camera_models/`, `loop_fusion/`, `global_fusion/`: from VINS-Fusion.
- `config/SKBT_280.yaml` and `config/uwb.yaml` hold the calibration of the published bag.
- One commit on `master` (2024-09-20, about a year before the conference); the branch `main` has only the licence and the README. One issue, open, without answer: #1 asks which paper the code belongs to. No pull requests or releases.

## Steps

1. **Paper.** Closed access (Semantic Scholar, OpenAlex and the institute's page list no full text; nothing on arXiv). Only the abstract could be read: initialization of unknown anchor coordinates with a dual sliding window, joint refinement of the anchors, tests on public datasets and a real experiment. The tables could not be read, from text or from a page image. Whether the public bag is the paper's real experiment is not known.
2. **Code against abstract.** `E_K_FILTER::setParameter` reads three anchors from `uwb.yaml`; no other line changes them. The unknown-anchor part cannot be replicated with this code.
3. **Data.** The README's Google Drive file downloads without login (sha256 `1f17d06d...45b8555`). `rosbag info`: 49.5 s, 1484 stereo pairs (30 Hz), 8181 IMU messages, 2968 motion-capture poses, 130 UWB messages (3.7 Hz). 13 motion-capture samples are lost (value 9999999) and 8 UWB messages have a range under 0.2 m, which the node skips.
4. **Conventions, checked before the first run.**
   - Motion capture is in millimetres. The authors subtract 193 mm from its height (`uwb/src/visualization.cpp`), and the anchor heights in `uwb.yaml` are 193 mm lower than those in `write_to_txt.cpp`, so anchors, VIO and shifted motion capture share one frame. In the runs the yaw between VIO and motion capture was under 2 deg.
   - With these anchors, the ranges agree with the motion capture best at zero time offset: bias 0.06 to 0.13 m, standard deviation 0.09 to 0.13 m.
5. **Upstream Dockerfile** (the one of VINS-Fusion): stops in `camera_models` (`Could not find a configuration file for package "OpenCV" that is compatible`: Kinetic has 3.3.1, the code asks for 4).
6. **Own image.** The README's first command, `catkin_make --only-pkg-with-deps uwb`, run here with `-j2`, fails on a clean clone:

   ```
   uwb/src/write_to_txt.cpp:6:10: fatal error: uwb/UWB_msg.h: No such file or directory
   ```

   `uwb/CMakeLists.txt` has no `add_dependencies` on the generated messages. Building the target `uwb_generate_messages_cpp` first solves it, without editing the sources. Built with 2 jobs. Two added lines in `uwb/CMakeLists.txt`, after the two `add_executable`, also solve it (tested on a clean copy with the three build commands of the README, `-j2`); without them a second try of the same command fails too:

   ```
   add_dependencies(visualization ${PROJECT_NAME}_generate_messages_cpp)
   add_dependencies(Write ${PROJECT_NAME}_generate_messages_cpp)
   ```
7. **Pass criterion, written before the first run and unchanged:** bag at 0.5x, 5 runs with UWB and 5 without, alternated. PASS when (1) all 10 runs end without crash or VINS reboot and with at least 95 % of the expected poses, and (2) the median ATE RMSE with UWB is lower than that of VIO alone. ATE: position, SE(3) alignment without scale, on `imu_propagate`, the topic the authors' logger records. The error without alignment is reported next to it. It has no minimum margin, which turned out to be a weakness: see Result.
8. **UWB off.** The code has no switch. In the copy of the config for the VIO runs, `uwb_topic` names a topic that nobody publishes; nothing else changes.
9. **Evaluator check.** `evo_ape` on two of the trajectories gives the same values: 0.0909 / 0.1180 m (UVINS run 1, aligned / not aligned) and 0.0899 / 0.1167 m (VIO run 3).
10. **Runs at 0.5x**, then 5 + 5 runs at 1.0x, then a diagnostic run (below). After the 0.5x runs one information line (difference and spread) was added to the demo and the image rebuilt; the 1.0x runs used the final image. The node and the criterion did not change.

## Result

Bag at 0.5x, `--cpus=3`, ATE RMSE in metres. Every run: 100 % of the expected poses, no image thrown, no reboot, no crash; 87 or 88 corrections in each UWB run.

| Run | With UWB, SE(3) | VIO alone, SE(3) | With UWB, not aligned | VIO alone, not aligned |
| --- | --- | --- | --- | --- |
| 1 | 0.091 | 0.104 | 0.118 | 0.121 |
| 2 | 0.103 | 0.104 | 0.117 | 0.121 |
| 3 | 0.103 | 0.090 | 0.123 | 0.117 |
| 4 | 0.101 | 0.100 | 0.120 | 0.124 |
| 5 | 0.103 | 0.104 | 0.123 | 0.121 |
| **Median** | **0.103** | **0.104** | **0.120** | **0.121** |
| Paper | not available | not available | not available | not available |

```
[demo] UVINS run 1: ATE RMSE SE3-aligned 0.091 m, not aligned 0.118 m, final error 0.092 m, yaw to mocap -1.85 deg (odometry topic: 0.091 / 0.118 m) | poses 100.1 %, first at 0.7 s, UWB corrections 87, thrown images 0, reboots 0, crash False
[demo] VIO   run 1: ATE RMSE SE3-aligned 0.104 m, not aligned 0.121 m, final error 0.080 m, yaw to mocap -1.75 deg (odometry topic: 0.103 / 0.121 m) | poses 100.1 %, first at 0.7 s, UWB corrections 0, thrown images 0, reboots 0, crash False
...
[demo] UVINS median ATE RMSE: SE3-aligned 0.103 m, not aligned 0.120 m
[demo] VIO   median ATE RMSE: SE3-aligned 0.104 m, not aligned 0.121 m
[demo] all runs complete: True; UWB lowers the median SE3-aligned ATE: True
[demo] RESULT: PASS
```

Both modes have the same remaining error: the estimated trajectory is about 5 % too large (with a free scale the ATE falls to 0.04 to 0.06 m).

### Second set, with the files of this branch (0.5x)

The image was built again from a fresh clone and the demo run once more: 10 complete runs, no crash, no reboot (85 to 87 corrections in the UWB runs).

| Topic | With UWB, 5 runs, SE(3) | Median | VIO alone, 5 runs, SE(3) | Median |
| --- | --- | --- | --- | --- |
| `imu_propagate` | 0.102, 0.109, 0.101, 0.101, 0.091 | 0.101 | 0.103, 0.114, 0.104, 0.104, 0.104 | 0.104 |
| `odometry` | 0.102, 0.101, 0.101, 0.101, 0.090 | 0.101 | 0.103, 0.103, 0.103, 0.103, 0.103 | 0.103 |

Both sets together (10 + 10 runs): the mean with UWB is 2.6 mm lower on `imu_propagate` (rank test, p = 0.06) and 2.1 mm lower on `odometry` (p = 0.014). This test was chosen after the runs. A very small effect is therefore possible, about 2 % of the error and far below the spread between runs (up to 24 mm). It is not the correction of the drift that `dP` asks for (median 0.24 m).

### Authors' playback rate (1.0x)

| Topic | With UWB, 5 runs, SE(3) | VIO alone, 5 runs, SE(3) |
| --- | --- | --- |
| `odometry` (after each window solve) | 0.101, 0.101, 0.103, 0.098, 0.102 | 0.103, 0.104, 0.104, 0.090, 0.103 |
| `imu_propagate` | 0.283, 0.102, 0.531, 0.586, 0.103 | 0.738, 0.591, 0.589, 0.314, 0.104 |

The demo also prints PASS here (medians 0.283 and 0.589 m), but this gap does not show an effect of UWB. `odometry` is equal in both modes. The errors of `imu_propagate` (up to 3 m, between about 17 and 41 s) are absent at 0.5x. The probable cause is that the estimator falls behind on 3 CPU cores, so that the IMU prediction runs for too long without an update.

### Why the corrections have no effect (diagnostic)

A scratch copy with only extra `printf` lines was run once at 0.5x (UWB 0.101 m, VIO 0.102 m).

- `Estimator::optimization()` adds `dP` to the two newest positions (`estimator.cpp:1092-1093`) before the Ceres solve. The problem has no term for the UWB, so IMU, visual and marginalization terms bring both poses back; `double2vector()` then puts the window back on the old position of frame 0.
- Over 87 corrections the median size of `dP` was 0.242 m (maximum 0.608 m). The regression of the change of the newest pose on `dP` gave 0.0005: about 0.05 % is kept. The oldest frame moved by exactly 0.
- `dP` against the motion capture, in the same run and only as an indication: at the 87 updates the RMSE (no alignment) was 0.142 m for the VIO and 0.280 m for VIO + `dP`. A time shift explains little of it: with shifts from -1.0 to +0.3 s the smallest values are 0.262 m (at -0.2 s) for VIO + `dP` and 0.133 m (at +0.1 s) for the VIO. In the horizontal plane the smallest values are 0.164 and 0.126 m. A large part is in the height (mean -0.14 m), which three anchors at similar heights (1.31 to 1.67 m) probably measure badly. The offset between the marker body and the IMU is not published, so this point stays open.
- The time alignment amplifies the noise: the range error (RMS per anchor) was 0.16 to 0.23 m in the raw ranges and 0.31 to 0.35 m after the 4-sample mean and the cubic interpolation.

**When does the correction stay?** The solver may also stop early (`max_num_iterations: 8`, `max_solver_time: 0.04`), so a slow computer could keep more of it. The same instrumented copy was run once with each of three iteration limits:

| `max_num_iterations` | Part of `dP` left (regression) | ATE with UWB | ATE of VIO alone |
| --- | --- | --- | --- |
| 1 | 67 % | 0.155 m | 0.108 m |
| 2 | 0.6 % | 0.105 m | 0.107 m |
| 8 (released) | under 0.1 % | 0.101 m | 0.089 m |

With one iteration the part left varies much between corrections (median 36 %, some nearly 100 %). So in these runs a large part stays only if the solver stops after its first iteration. One run per row: the ATE values show no trend by themselves. No other output of the released node (`path`, `odometry`, `imu_propagate`, `keyframe_pose`) adds `dP`; the marginalization prior is built from the poses after the solve. The logger also subscribes to `/UWB_module/optimization_result`, but no code in the repository publishes it.

Questions for the authors: is the correction meant to survive the window optimization, for example as a prior or as a separate transform like that of loop closure? Is this the version used for the paper?

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/SKBT-lab__UVINS-Ultra-Wideband-assisted-VIO-Correction-System.git
cd SKBT-lab__UVINS-Ultra-Wideband-assisted-VIO-Correction-System
docker build -f docker/Dockerfile.demo -t uvins:demo .
docker/fetch_data.sh <data>
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <data>:/data:ro uvins:demo
```

About 20 minutes. `-e RATE=1.0` plays the bag at the original speed, `-e RUNS=1` makes one run per mode, `-v <out>:/out -e UVINS_OUT=/out` keeps trajectories and node logs (`<out>` must be writable by user 1000).

The demo now prints each criterion (C1: all runs complete; C2: lower median with UWB, no minimum margin). Its exit code covers C1 only; `-e STRICT=1` asks for both. The output under "Result" is from the first version, which asked for both.

## Limitations / notes

- One sequence of 49.5 s and about 17 m. The VIO drifts little in it, so it leaves little room for a UWB correction; longer sequences could behave differently.
- The position compared is that of the motion-capture marker body, not of the IMU; the offset between them is not published. A fitted offset lowers the ATE of both modes in the same way (to 0.07 to 0.08 m).
- The diagnostic numbers come from one instrumented run.
- Playback at 0.5x instead of the README's 1.0x, decided before the first run, to leave enough computing time on three CPU cores. CPU only; no timing was compared.
- `loop_fusion` and `global_fusion` were built but not run (the authors' launch file does not start them either).

## Reviewer note (2026-12-24)

- ATE RMSE of all 20 runs recomputed from the recorded text trajectories with an own evaluator: same values (0.5x: 0.103 m with UWB, 0.104 m without; 1.0x, topic `odometry`: 0.101 and 0.103 m).
- The code at `estimator.cpp:1092-1093` was read: `dP` changes only the starting values of the two newest poses, and no UWB residual is added to the problem. The instrumented run agrees (87 corrections, median 0.242 m; median net shift along `dP` 0.0001 of it).
- The criterion had no minimum margin, so its PASS shows only that the system runs. The effect of UWB, the anchors with unknown position and the paper's numbers were not verified: `partial`.
