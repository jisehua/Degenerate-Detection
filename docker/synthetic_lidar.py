#!/usr/bin/env python3
"""Synthetic VLP-16 publisher + evaluator for the degeneracy-detection demo.

Ray-casts a simulated 16-beam LiDAR in two environments and publishes the scans
on /velodyne_points (frame "velodyne") for the upstream `align` node:

  * room     : a 24 x 14 x 4 m hall with box pillars -> well constrained,
  * corridor : an infinitely long 3 m wide corridor  -> degenerate along x.

The sensor moves `~step` (default 0.1 m) along x per scan. After each scan it waits for the
`align` node to append the degeneracy factor (largest eigenvalue of the NDT
Hessian at the first iteration) to `save_path`, then compares both segments.
The paper's factor is negative; its magnitude collapses in degenerate scenes.
"""
import os
import sys
import time

import numpy as np
import rospy
from sensor_msgs import point_cloud2
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header

ELEV = np.deg2rad(np.linspace(-15.0, 15.0, 16))
AZIM = np.deg2rad(np.arange(0.0, 360.0, 0.4))
MAX_RANGE = 100.0
SENSOR_Z = 0.0


def ray_dirs():
    el, az = np.meshgrid(ELEV, AZIM, indexing="ij")
    d = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], -1)
    return d.reshape(-1, 3)


def slab(o, d, lo, hi):
    """Ray/AABB slab test. Returns (t_near, t_far) per ray."""
    with np.errstate(divide="ignore", invalid="ignore"):
        inv = 1.0 / d
        t1 = (lo - o) * inv
        t2 = (hi - o) * inv
    tmin = np.nanmax(np.minimum(t1, t2), axis=1)
    tmax = np.nanmin(np.maximum(t1, t2), axis=1)
    return tmin, tmax


def cast(origin, d, enclosure, obstacles):
    o = np.broadcast_to(origin, d.shape)
    _, t = slab(o, d, *enclosure)  # inside the enclosure: exit distance
    for lo, hi in obstacles:
        tn, tf = slab(o, d, lo, hi)
        hit = (tn <= tf) & (tn > 0.05)
        t = np.where(hit & (tn < t), tn, t)
    t = np.where(np.isfinite(t), t, np.inf)
    keep = (t > 0.5) & (t < MAX_RANGE)
    return d[keep] * t[keep, None]  # points in the sensor frame


def make_env(name):
    if name == "room":
        enclosure = (np.array([-8.0, -7.0, -1.2]), np.array([16.0, 7.0, 2.8]))
        obstacles = []
        for cx, cy in [(-3, 3.5), (2, -4), (6, 4), (10, -2.5), (13, 3), (4, 0.0 + 2.2)]:
            obstacles.append((np.array([cx - 0.5, cy - 0.5, -1.2]), np.array([cx + 0.5, cy + 0.5, 2.8])))
        obstacles.append((np.array([-6.0, -6.9, -1.2]), np.array([-4.0, -5.0, 0.0])))  # a crate
        return enclosure, obstacles
    # corridor: unbounded along x (well beyond MAX_RANGE)
    enclosure = (np.array([-1e4, -1.5, -1.2]), np.array([1e4, 1.5, 1.8]))
    return enclosure, []


def scans(name, n, rng, step):
    enclosure, obstacles = make_env(name)
    d = ray_dirs()
    for i in range(n):
        origin = np.array([step * i, 0.0, SENSOR_Z])
        pts = cast(origin, d, enclosure, obstacles)
        pts = pts + rng.normal(0.0, 0.01, pts.shape)
        yield pts.astype(np.float32)


def nlines(path):
    if not os.path.exists(path):
        return 0
    with open(path) as f:
        return sum(1 for l in f if l.strip())


def read_last(path):
    with open(path) as f:
        return float([l for l in f if l.strip()][-1])


def main():
    rospy.init_node("synthetic_lidar")
    save_path = rospy.get_param("save_path")
    n = int(rospy.get_param("~scans_per_env", 8))
    ratio_thr = float(rospy.get_param("~ratio_threshold", 0.3))
    step = float(rospy.get_param("~step", 0.1))  # m per scan (1 m/s at 10 Hz)
    pub = rospy.Publisher("/velodyne_points", PointCloud2, queue_size=1)
    if os.path.exists(save_path):
        os.remove(save_path)

    deadline = time.time() + 30
    while pub.get_num_connections() == 0 and time.time() < deadline and not rospy.is_shutdown():
        time.sleep(0.2)
    time.sleep(1.0)

    rng = np.random.default_rng(0)
    results = {"room": [], "corridor": []}
    seq = 0
    for env in ["room", "corridor"]:
        for k, pts in enumerate(scans(env, n, rng, step)):
            before = nlines(save_path)
            hdr = Header(stamp=rospy.Time.now(), frame_id="velodyne", seq=seq)
            pub.publish(point_cloud2.create_cloud_xyz32(hdr, pts))
            seq += 1
            if seq == 1:  # first scan only sets the target cloud
                time.sleep(1.0)
                continue
            t0 = time.time()
            val = None
            while time.time() - t0 < 10 and not rospy.is_shutdown():
                if nlines(save_path) > before:
                    val = read_last(save_path)
                    break
                time.sleep(0.05)
            if k == 0:  # pair straddles the environment switch: discard
                rospy.loginfo("[demo] %s scan %d (%d pts): transition pair, D=%s (ignored)", env, k, len(pts), val)
                continue
            rospy.loginfo("[demo] %s scan %d (%d pts): degeneracy factor D=%s", env, k, len(pts), val)
            results[env].append(val)

    ok = True
    means = {}
    for env, vals in results.items():
        good = [v for v in vals if v is not None]
        if len(good) < len(vals) // 2 + 1:
            rospy.logerr("[demo] %s: only %d/%d factors received", env, len(good), len(vals))
            ok = False
        means[env] = float(np.mean(np.abs(good))) if good else float("nan")
        rospy.loginfo("[demo] %-8s mean |D| = %.3f over %d scans", env, means[env], len(good))
    ratio = means["corridor"] / means["room"] if means["room"] > 0 else float("nan")
    rospy.loginfo("[demo] |D| corridor / |D| room = %.4f (threshold %.2f)", ratio, ratio_thr)
    ok = ok and np.isfinite(ratio) and ratio < ratio_thr
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"), flush=True)
    rospy.signal_shutdown("done")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
