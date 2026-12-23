#!/usr/bin/env python3
"""Read a rosbag once and save what the evaluation needs: message counts, image stamps, wheel and gyro data.

Usage: bag_info.py <bag> <output .npz>
"""
import sys

import numpy as np
import rosbag

COLOR = "/camera/color/image_raw"
DEPTH = "/camera/aligned_depth_to_color/image_raw"
IMU = "/camera/imu"
WHEEL = "/odom"


def main():
    bag_path, out = sys.argv[1:3]
    stamps = {COLOR: [], DEPTH: [], IMU: [], WHEEL: []}
    odom, gyro = [], []
    first = None
    with rosbag.Bag(bag_path) as bag:
        topics = bag.get_type_and_topic_info().topics
        for name, info in sorted(topics.items()):
            print("[bag] %-45s %-32s %6d" % (name, info.msg_type, info.message_count))
        for topic, msg, rec in bag.read_messages(topics=list(stamps)):
            t = msg.header.stamp.to_sec()
            first = rec.to_sec() if first is None else first
            stamps[topic].append(t)
            if topic == WHEEL:
                p, v = msg.pose.pose, msg.twist.twist
                odom.append([t, p.position.x, p.position.y, v.linear.x, v.linear.y, v.angular.z])
            elif topic == IMU:
                w = msg.angular_velocity
                gyro.append([t, w.x, w.y, w.z])
    for name, values in stamps.items():
        steps = np.diff(values) if len(values) > 1 else np.zeros(1)
        print("[bag] %-45s n=%d span=%.2f s median dt=%.4f max dt=%.4f backwards=%d"
              % (name, len(values), values[-1] - values[0] if values else 0, np.median(steps),
                 steps.max(), (steps <= 0).sum()))
    np.savez(out, color=stamps[COLOR], depth=stamps[DEPTH], imu=stamps[IMU], wheel=stamps[WHEEL],
             odom=np.array(odom), gyro=np.array(gyro), first=first)


if __name__ == "__main__":
    main()
