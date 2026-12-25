#!/usr/bin/env python3
"""Plays the authors' bag into uvins_node with and without UWB and compares both with motion capture.

Without UWB, only the name of the UWB topic changes in a copy of the configuration: the node then
never gets a range and is plain stereo-inertial VINS-Fusion.

Two criteria, fixed before the first run, are printed: C1, all runs are complete; C2, the median error with
UWB is lower than without. C2 has no minimum margin: compare the difference with the spread between runs.
The exit code covers C1 only (the system runs); STRICT=1 asks for both.
"""
import os
import re
import shutil
import signal
import subprocess  # nosec B404
import sys
import tempfile
import time

import numpy as np
import rosgraph

import evaluate

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NODE = "/catkin_ws/devel/lib/uvins/uvins_node"
BAG = os.environ.get("UVINS_BAG", "/data/UVINS_Dataset.bag")
RATE = os.environ.get("RATE", "0.5")
RUNS = int(os.environ.get("RUNS", "5"))
MIN_POSES = 0.95
STRICT = os.environ.get("STRICT", "0") == "1"


def start(cmd, log):
    env = dict(os.environ)
    paths = "/catkin_ws/devel/lib:/opt/ros/noetic/lib"
    env["LD_LIBRARY_PATH"] = paths + ":" + env.get("LD_LIBRARY_PATH", "")
    return subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, env=env)  # nosec B603


def stop(proc):
    if proc.poll() is None:
        proc.send_signal(signal.SIGINT)
        try:
            proc.wait(15)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def make_config(out, use_uwb):
    """Copy of the authors' configuration with a writable output path."""
    cfg = os.path.join(out, "config")
    shutil.copytree(os.path.join(REPO, "config"), cfg)
    path = os.path.join(cfg, "SKBT_280.yaml")
    with open(path, encoding="utf-8") as f:
        text = f.read()
    text = re.sub(r'(?m)^output_path:.*$', 'output_path: "%s"' % out, text)
    if not use_uwb:
        text = re.sub(r'(?m)^uwb_topic:.*$', 'uwb_topic: "/uwb_disabled"', text)
    with open(path, "w", encoding="utf-8") as f:
        f.write(text)
    return path


def run_once(out, use_uwb, gt, images):
    os.makedirs(out)
    config = make_config(out, use_uwb)
    rec = os.path.join(out, "run.bag")
    with open(os.path.join(out, "node.log"), "w", encoding="utf-8") as log, \
            open(os.path.join(out, "tools.log"), "w", encoding="utf-8") as tools:
        node = start([NODE, config, "__name:=uvins"], log)
        recorder = start(["rosbag", "record", "-q", "-O", rec, "/uvins/imu_propagate", "/uvins/odometry"], tools)
        time.sleep(4)
        player = start(["rosbag", "play", "-q", "-r", RATE, "-d", "2", BAG], tools)
        player.wait()
        time.sleep(3)
        crashed = node.poll() is not None
        stop(recorder)
        stop(node)
    with open(os.path.join(out, "node.log"), encoding="utf-8", errors="replace") as f:
        text = f.read()
    tracks = evaluate.read_run(rec)
    odom = tracks["odometry"]
    result = {"crashed": crashed, "reboots": text.count("system reboot"), "corrections": text.count("dP:"),
              "thrown": text.count("throw img"), "poses": 0.0}
    if len(odom):
        expected = (images >= odom[0, 0] - 1e-4).sum() / 2.0
        result["poses"] = len(odom) / expected
        result["start"] = odom[0, 0] - images[0]
        for name, track in tracks.items():
            np.savetxt(os.path.join(out, name + ".txt"), track, fmt="%.6f")
            result[name] = evaluate.ate(track, gt)
    return result


def main():
    if not os.path.isfile(BAG):
        print("[demo] no bag at %s: see docker/fetch_data.sh" % BAG)
        print("[demo] RESULT: FAIL")
        return 1
    out = os.environ.get("UVINS_OUT") or tempfile.mkdtemp(prefix="uvins_")
    gt, images = evaluate.read_ground_truth(BAG)
    print("[demo] results in %s; bag at %sx, %d runs per mode" % (out, RATE, RUNS))
    results = {"UVINS": [], "VIO": []}
    with open(os.path.join(out, "roscore.log"), "w", encoding="utf-8") as log:
        core = start(["roscore"], log)
        while not rosgraph.is_master_online():
            time.sleep(0.5)
        try:
            for i in range(RUNS):
                for mode in results:
                    r = run_once(os.path.join(out, "%s_%d" % (mode, i + 1)), mode == "UVINS", gt, images)
                    results[mode].append(r)
                    if "imu_propagate" not in r:
                        print("[demo] %-5s run %d: no trajectory %s" % (mode, i + 1, r))
                        continue
                    a, o = r["imu_propagate"], r["odometry"]
                    print("[demo] %-5s run %d: ATE RMSE SE3-aligned %.3f m, not aligned %.3f m, final error %.3f m, "
                          "yaw to mocap %.2f deg (odometry topic: %.3f / %.3f m) | poses %.1f %%, first at %.1f s, "
                          "UWB corrections %d, thrown images %d, reboots %d, crash %s"
                          % (mode, i + 1, a["se3"], a["raw"], a["end"], a["yaw"], o["se3"], o["raw"],
                             100 * r["poses"], r["start"], r["corrections"], r["thrown"], r["reboots"],
                             r["crashed"]))
        finally:
            stop(core)
    runs = results["UVINS"] + results["VIO"]
    good = all("imu_propagate" in r and not r["crashed"] and r["reboots"] == 0 and r["poses"] >= MIN_POSES
               for r in runs)
    med = {}
    for mode, rs in results.items():
        for key in ("se3", "raw"):
            med[mode, key] = float(np.median([r["imu_propagate"][key] if "imu_propagate" in r else np.inf
                                              for r in rs]))
        print("[demo] %-5s median ATE RMSE: SE3-aligned %.3f m, not aligned %.3f m"
              % (mode, med[mode, "se3"], med[mode, "raw"]))
    spread = max(np.ptp([r["imu_propagate"]["se3"] for r in rs if "imu_propagate" in r] or [0.0])
                 for rs in results.values())
    print("[demo] difference of the medians (VIO - UVINS) %.4f m; spread between runs of one mode %.4f m"
          % (med["VIO", "se3"] - med["UVINS", "se3"], spread))
    better = med["UVINS", "se3"] < med["VIO", "se3"]
    gain = med["VIO", "se3"] - med["UVINS", "se3"]
    print("[demo] C1 all runs complete, no crash, no reboot, at least %d %% of the poses: %s"
          % (100 * MIN_POSES, "PASS" if good else "FAIL"))
    print("[demo] C2 median ATE lower with UWB than without: %s%s"
          % ("PASS" if better else "FAIL",
             " (the difference is not larger than the spread between runs: no benefit shown)"
             if better and gain <= spread else ""))
    passed = good and (better or not STRICT)
    print("[demo] RESULT: %s (%s)" % ("PASS" if passed else "FAIL", "C1 and C2" if STRICT else "C1, the system runs"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
