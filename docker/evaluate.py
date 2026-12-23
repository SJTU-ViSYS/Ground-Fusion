#!/usr/bin/env python3
"""ATE RMSE of one estimated trajectory, with our own code and with evo.

Position error after a rigid (rotation + translation, no scale) least-squares alignment.
Own code: the estimate is interpolated at the ground-truth stamps. evo: nearest stamp (0.05 s).
Ground truth columns: t x y z qw qx qy qz. Only the positions are used: the exponents of very small
quaternion entries were lost when the files were written.

Usage: evaluate.py <gt> <estimate> <bag npz> [--first SECONDS] [--label TEXT] [--kind vio|odom|imuodom]
"""
import argparse

import numpy as np
from evo.core import geometry, metrics, sync
from evo.core.trajectory import PoseTrajectory3D


def align(src, dst):
    """Rotation and translation that map src on dst (Kabsch)."""
    ms, md = src.mean(0), dst.mean(0)
    u, _, vt = np.linalg.svd((dst - md).T @ (src - ms))
    rot = u @ np.diag([1, 1, np.sign(np.linalg.det(u @ vt))]) @ vt
    return rot, md - rot @ ms


def own_ate(gt, est):
    """RMSE, maximum error and number of ground-truth poses inside the span of the estimate."""
    inside = (gt[:, 0] >= est[0, 0]) & (gt[:, 0] <= est[-1, 0])
    ref = gt[inside]
    pos = np.column_stack([np.interp(ref[:, 0], est[:, 0], est[:, k]) for k in (1, 2, 3)])
    rot, trans = align(pos, ref[:, 1:4])
    err = np.linalg.norm(pos @ rot.T + trans - ref[:, 1:4], axis=1)
    return np.sqrt((err ** 2).mean()), err.max(), len(ref)


def evo_ate(gt, est):
    """The same number from evo (evo_ape tum -a --t_max_diff 0.05)."""
    def traj(a):
        quat = np.tile([1.0, 0, 0, 0], (len(a), 1))
        return PoseTrajectory3D(a[:, 1:4], quat, a[:, 0])
    ref, cur = sync.associate_trajectories(traj(gt), traj(est), max_diff=0.05)
    try:
        cur.align(ref)
    except geometry.GeometryException:  # the estimate does not move: evo cannot align it
        return float("nan"), ref.num_poses
    ape = metrics.APE(metrics.PoseRelation.translation_part)
    ape.process_data((ref, cur))
    return ape.get_statistic(metrics.StatisticsType.rmse), ref.num_poses


def dead_reckoning(info, gyro_yaw):
    """Integrate the wheel speed with the wheel yaw rate or with the camera gyro (-y is up)."""
    odom = info["odom"]
    rate = np.interp(odom[:, 0], info["gyro"][:, 0], -info["gyro"][:, 2]) if gyro_yaw else odom[:, 5]
    dt = np.diff(odom[:, 0], prepend=odom[0, 0])
    yaw = np.cumsum(rate * dt)
    vx, vy = odom[:, 3], odom[:, 4]
    x = np.cumsum((vx * np.cos(yaw) - vy * np.sin(yaw)) * dt)
    y = np.cumsum((vx * np.sin(yaw) + vy * np.cos(yaw)) * dt)
    return np.column_stack([odom[:, 0], x, y, np.zeros_like(x)])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("gt")
    parser.add_argument("estimate")
    parser.add_argument("info")
    parser.add_argument("--first", type=float, default=0)
    parser.add_argument("--label", default="")
    parser.add_argument("--kind", default="vio")
    args = parser.parse_args()
    gt = np.loadtxt(args.gt)[:, :4]
    info = np.load(args.info)
    if args.kind == "odom":
        o = info["odom"]
        est = np.column_stack([o[:, 0], o[:, 1], o[:, 2], np.zeros(len(o))])
    elif args.kind == "imuodom":
        est = dead_reckoning(info, True)
    else:
        est = np.loadtxt(args.estimate, ndmin=2)
        if est.shape[0] < 3:
            print("[eval] %s poses=%d ate=nan coverage=0.0000" % (args.label, est.shape[0]))
            return
        est = est[:, :4]
    # duplicated stamps would break the interpolation
    est = est[np.concatenate([[True], np.diff(est[:, 0]) > 0])]
    # first image; the first IMU message of static1 carries a stamp 4 s before the bag starts
    start = info["color"][0]
    # ground truth that the bag covers
    gt = gt[(gt[:, 0] >= info["color"][0]) & (gt[:, 0] <= info["color"][-1])]
    if args.first:
        gt = gt[gt[:, 0] <= start + args.first]
    rmse, worst, used = own_ate(gt, est)
    evo_rmse, evo_n = evo_ate(gt, est)
    color = info["color"]
    inside = color[(color >= est[0, 0] - 1e-3) & (color <= est[-1, 0] + 1e-3)]
    gaps = np.diff(est[:, 0])
    print("[eval] %s ate=%.4f evo=%.4f max=%.3f coverage=%.4f gt_used=%d/%d evo_pairs=%d poses=%d "
          "images_in_span=%d max_gap=%.3f init_s=%.2f finite=%d"
          % (args.label, rmse, evo_rmse, worst, used / len(gt), used, len(gt), evo_n, len(est),
             len(inside), gaps.max(), est[0, 0] - start, np.isfinite(est).all()))


if __name__ == "__main__":
    main()
