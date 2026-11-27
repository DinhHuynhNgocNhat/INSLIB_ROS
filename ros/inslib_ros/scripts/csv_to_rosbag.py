#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Convert an INSLIB dataset (imu.csv, gnss.csv) into a ROS 2 bag.

The dataset is in INSLIB conventions (body FRD, world NED). The bag is written
in ROS conventions (REP-103: body FLU, world ENU) so that it looks exactly like
data from a real ROS driver; the node converts back. Bag time = dataset t_us.

  topics: /imu/data  sensor_msgs/msg/Imu
          /gnss/fix  sensor_msgs/msg/NavSatFix
          /gnss/vel  geometry_msgs/msg/TwistWithCovarianceStamped  (vel_ok rows)

Usage:
  pip install rosbags
  python3 csv_to_rosbag.py ~/INSLIB_ROS/datasets/pedestrian/07_outdoor_only bags/pedestrian_07
  ros2 bag info bags/pedestrian_07
"""
import argparse
import csv
import os
import sys

import numpy as np

try:
    from rosbags.rosbag2 import Writer
    from rosbags.typesys import Stores, get_typestore
except ImportError:  # pragma: no cover
    sys.exit("rosbags missing: pip install rosbags")


def read_csv(path):
    """Rows of floats, '#' comment lines skipped, empty cells -> nan."""
    rows = []
    with open(path, newline="") as f:
        for r in csv.reader(f):
            if not r or r[0].lstrip().startswith("#"):
                continue
            rows.append([float(x) if x.strip() else float("nan") for x in r])
    return rows


def frd_to_flu(v):
    return (v[0], -v[1], -v[2])


def ned_to_enu(v):
    return (v[1], v[0], -v[2])


def cov_ned6_to_enu_rowmajor(nn, ne, nd, ee, ed, dd):
    """Upper triangle of a NED covariance -> full 3x3 ENU, row-major (ROS)."""
    return np.array([ee, ne, -ed,
                     ne, nn, -nd,
                     -ed, -nd, dd], dtype=np.float64)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("dataset", help="folder with imu.csv and gnss.csv")
    ap.add_argument("out", help="output bag folder (must not exist)")
    ap.add_argument("--no-vel", action="store_true", help="do not write /gnss/vel")
    ap.add_argument("--imu-frame", default="imu_link")
    ap.add_argument("--gnss-frame", default="gnss_link")
    args = ap.parse_args()

    if os.path.exists(args.out):
        sys.exit(f"{args.out} exists - remove it first")

    ts = get_typestore(Stores.ROS2_JAZZY)
    T = ts.types
    Time = T["builtin_interfaces/msg/Time"]
    Header = T["std_msgs/msg/Header"]
    Vector3 = T["geometry_msgs/msg/Vector3"]
    Quaternion = T["geometry_msgs/msg/Quaternion"]
    Imu = T["sensor_msgs/msg/Imu"]
    NavSatFix = T["sensor_msgs/msg/NavSatFix"]
    NavSatStatus = T["sensor_msgs/msg/NavSatStatus"]
    Twist = T["geometry_msgs/msg/Twist"]
    TwistWithCovariance = T["geometry_msgs/msg/TwistWithCovariance"]
    TwistWithCovarianceStamped = T["geometry_msgs/msg/TwistWithCovarianceStamped"]

    def header(t_us, frame):
        return Header(stamp=Time(sec=int(t_us // 1_000_000), nanosec=int(t_us % 1_000_000) * 1000),
                      frame_id=frame)

    imu = read_csv(os.path.join(args.dataset, "imu.csv"))
    gnss = read_csv(os.path.join(args.dataset, "gnss.csv"))

    events = []  # (t_us, order, topic, msg); order: gnss before imu at equal t
    for r in imu:
        # t_us, gyr_frd_xyz [rad/s], acc_frd_xyz [m/s^2] (specific force)
        t = int(r[0])
        g = frd_to_flu(r[1:4])
        a = frd_to_flu(r[4:7])
        cov_unknown = np.zeros(9, dtype=np.float64)
        orient_cov = np.zeros(9, dtype=np.float64)
        orient_cov[0] = -1.0  # REP-145: no orientation estimate
        msg = Imu(header=header(t, args.imu_frame),
                  orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0),
                  orientation_covariance=orient_cov,
                  angular_velocity=Vector3(x=g[0], y=g[1], z=g[2]),
                  angular_velocity_covariance=cov_unknown,
                  linear_acceleration=Vector3(x=a[0], y=a[1], z=a[2]),
                  linear_acceleration_covariance=cov_unknown.copy())
        events.append((t, 1, "/imu/data", msg, Imu.__msgtype__))

    n_vel = 0
    for r in gnss:
        # t_us, lat_deg, lon_deg, h_m, cov_pos_ned(nn,ne,nd,ee,ed,dd), vn,ve,vd, cov_vel_ned(6), vel_ok
        t = int(r[0])
        cov = cov_ned6_to_enu_rowmajor(*r[4:10])
        fix = NavSatFix(header=header(t, args.gnss_frame),
                        status=NavSatStatus(status=NavSatStatus.STATUS_FIX,
                                            service=NavSatStatus.SERVICE_GPS),
                        latitude=r[1], longitude=r[2], altitude=r[3],
                        position_covariance=cov,
                        position_covariance_type=NavSatFix.COVARIANCE_TYPE_KNOWN)
        events.append((t, 0, "/gnss/fix", fix, NavSatFix.__msgtype__))

        if not args.no_vel and len(r) > 19 and r[19] > 0.5:
            v = ned_to_enu(r[10:13])
            c6 = np.zeros(36, dtype=np.float64)
            c3 = cov_ned6_to_enu_rowmajor(*r[13:19])
            for i in range(3):
                for j in range(3):
                    c6[i * 6 + j] = c3[i * 3 + j]
            for i in range(3, 6):
                c6[i * 6 + i] = -1.0  # angular part unknown
            vel = TwistWithCovarianceStamped(
                header=header(t, args.gnss_frame),
                twist=TwistWithCovariance(
                    twist=Twist(linear=Vector3(x=v[0], y=v[1], z=v[2]),
                                angular=Vector3(x=0.0, y=0.0, z=0.0)),
                    covariance=c6))
            events.append((t, 0, "/gnss/vel", vel, TwistWithCovarianceStamped.__msgtype__))
            n_vel += 1

    events.sort(key=lambda e: (e[0], e[1]))

    try:
        writer = Writer(args.out, version=8)  # rosbags >= 0.10
    except TypeError:
        writer = Writer(args.out)
    with writer:
        conns = {}
        for t, _, topic, msg, msgtype in events:
            if topic not in conns:
                conns[topic] = writer.add_connection(topic, msgtype, typestore=ts)
            writer.write(conns[topic], t * 1000, ts.serialize_cdr(msg, msgtype))

    dur = (events[-1][0] - events[0][0]) * 1e-6
    print(f"wrote {args.out}: {len(imu)} imu, {len(gnss)} fix, {n_vel} vel, {dur:.1f} s")


if __name__ == "__main__":
    main()