#!/usr/bin/env python3
"""Position error (ATE RMSE) of a recorded UVINS run against the motion capture of the authors' bag."""
import numpy as np
import rosbag

GT_TOPIC = "/vrpn_client_node/XY_Bigbaby/pose"
IMAGE_TOPIC = "/camera/infra1/image_rect_raw"
# Height offset between motion capture and anchor/VIO frame (uwb/src/visualization.cpp of the authors).
GT_Z_OFFSET = 0.193
MAX_GT_GAP = 0.1


def read_ground_truth(bag_path):
    """Motion-capture positions in metres, without the lost samples (9999999), and the image stamps."""
    rows, images = [], []
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, _ in bag.read_messages(topics=[GT_TOPIC, IMAGE_TOPIC]):
            if topic == IMAGE_TOPIC:
                images.append(msg.header.stamp.to_sec())
                continue
            p = msg.pose.position
            if max(abs(p.x), abs(p.y), abs(p.z)) < 100000:
                rows.append((msg.header.stamp.to_sec(), p.x / 1000, p.y / 1000, p.z / 1000 - GT_Z_OFFSET))
    rows = np.array(rows)
    _, unique = np.unique(rows[:, 0], return_index=True)
    return rows[unique], np.array(images)


def read_run(bag_path):
    """Recorded trajectories: {topic name: array of stamp, x, y, z}."""
    out = {"imu_propagate": [], "odometry": []}
    with rosbag.Bag(bag_path) as bag:
        for topic, msg, _ in bag.read_messages():
            name = topic.rsplit("/", 1)[-1]
            if name in out:
                p = msg.pose.pose.position
                out[name].append((msg.header.stamp.to_sec(), p.x, p.y, p.z))
    return {k: np.array(v).reshape(-1, 4) for k, v in out.items()}


def associate(est, gt):
    """Ground truth interpolated at the stamps of the estimate; none across gaps of more than 0.1 s."""
    right = np.searchsorted(gt[:, 0], est[:, 0])
    ok = (right > 0) & (right < len(gt))
    est, right = est[ok], right[ok]
    ok = gt[right, 0] - gt[right - 1, 0] <= MAX_GT_GAP
    est = est[ok]
    ref = np.column_stack([np.interp(est[:, 0], gt[:, 0], gt[:, i]) for i in (1, 2, 3)])
    return est[:, 1:], ref


def align_se3(est, ref):
    """Rotation and translation (no scale) that best move est onto ref (Umeyama)."""
    ce, cr = est.mean(0), ref.mean(0)
    u, _, vt = np.linalg.svd((ref - cr).T @ (est - ce))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return rot, cr - rot @ ce


def rmse(diff):
    return float(np.sqrt((diff ** 2).sum(1).mean()))


def ate(est, gt):
    """ATE RMSE with SE(3) alignment and without alignment, final error, rotation (deg) of the alignment."""
    p, ref = associate(est, gt)
    rot, trans = align_se3(p, ref)
    yaw = float(np.degrees(np.arctan2(rot[1, 0], rot[0, 0])))
    return {"se3": rmse(p @ rot.T + trans - ref), "raw": rmse(p - ref),
            "end": float(np.linalg.norm(p[-1] - ref[-1])), "yaw": yaw, "n": len(p)}
