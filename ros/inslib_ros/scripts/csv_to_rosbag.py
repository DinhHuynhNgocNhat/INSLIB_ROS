#!/usr/bin/env python3
# SPDX-License-Identifier: AGPL-3.0-or-later
"""Convert an INSLIB dataset (imu.csv, gnss.csv) into a ROS 2 bag.

The dataset is in INSLIB conventions (body FRD, world NED). The bag is written
in ROS conventions (REP-103: body FLU, world ENU) so that it looks exactly like
data from a real ROS driver; the node converts back. Bag time = dataset t_us.

  topics: /imu/data  sensor_msgs/msg/Imu
          /gnss/fix  sensor_msgs/msg/NavSatFix
          /gnss/vel  geometry_msgs/msg/TwistWithCovarianceStamped  (vel_ok rows)

Works for every dataset in INSLIB's replay format (datasets/replay_format.py):
  * file names come from the optional `inputs:` section of config.yaml
    (e.g. simulated/* uses IMU.csv / GNSS.csv), default imu.csv / gnss.csv
  * a GNSS fix whose covariance diagonal is 0 means "unknown" in that format;
    it is written with COVARIANCE_TYPE_UNKNOWN so the node uses its fallback
  * datasets whose time starts near 0 are shifted by --time-offset-s
    (ROS treats time 0 as "not set")

Usage:
  pip install rosbags
  mkdir -p $INSLIB/ros/bags
  python3 $INSLIB/ros/inslib_ros/scripts/csv_to_rosbag.py \
      $INSLIB/datasets/pedestrian/07_outdoor_only $INSLIB/ros/bags/pedestrian_07
  ros2 bag info $INSLIB/ros/bags/pedestrian_07
"""
import argparse
import csv
import os
import sys

import numpy as np
import yaml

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


def stream_files(dataset):
    """imu/gnss file names, honouring config.yaml's optional inputs: section."""
    files = {"imu": "imu.csv", "gnss": "gnss.csv"}
    cfg_path = os.path.join(dataset, "config.yaml")
    if os.path.exists(cfg_path):
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f) or {}
        for k, v in (cfg.get("inputs") or {}).items():
            if k in files:
                files[k] = v
    return {k: os.path.join(dataset, v) for k, v in files.items()}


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
    ap.add_argument("--time-offset-s", type=float, default=None,
                    help="added to every t_us; default: 1.0 if the data starts before 1 s, else 0")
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

    files = stream_files(args.dataset)
    imu = read_csv(files["imu"])
    gnss = read_csv(files["gnss"])
    t_first = min(imu[0][0], gnss[0][0]) if gnss else imu[0][0]
    offset_s = args.time_offset_s if args.time_offset_s is not None else (1.0 if t_first < 1e6 else 0.0)
    off_us = int(round(offset_s * 1e6))
    print(f"imu: {files['imu']}\ngnss: {files['gnss']}\ntime offset: {offset_s:g} s")

    events = []  # (t_us, order, topic, msg); order: gnss before imu at equal t
    for r in imu:
        # t_us, gyr_frd_xyz [rad/s], acc_frd_xyz [m/s^2] (specific force)
        t = int(r[0]) + off_us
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

    n_vel = n_unknown_cov = 0
    for r in gnss:
        # t_us, lat_deg, lon_deg, h_m, cov_pos_ned(nn,ne,nd,ee,ed,dd), vn,ve,vd, cov_vel_ned(6), vel_ok
        t = int(r[0]) + off_us
        cov = cov_ned6_to_enu_rowmajor(*r[4:10])
        known = r[4] > 0 and r[7] > 0 and r[9] > 0  # replay format: 0 on the diagonal = unknown
        if not known:
            cov = np.zeros(9, dtype=np.float64)
            n_unknown_cov += 1
        fix = NavSatFix(header=header(t, args.gnss_frame),
                        status=NavSatStatus(status=NavSatStatus.STATUS_FIX,
                                            service=NavSatStatus.SERVICE_GPS),
                        latitude=r[1], longitude=r[2], altitude=r[3],
                        position_covariance=cov,
                        position_covariance_type=(NavSatFix.COVARIANCE_TYPE_KNOWN if known
                                                  else NavSatFix.COVARIANCE_TYPE_UNKNOWN))
        events.append((t, 0, "/gnss/fix", fix, NavSatFix.__msgtype__))

        vel_cov_known = len(r) > 18 and r[13] > 0 and r[16] > 0 and r[18] > 0
        if not args.no_vel and len(r) > 19 and r[19] > 0.5 and vel_cov_known:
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
    if n_unknown_cov:
        print(f"note: {n_unknown_cov} fixes without covariance -> COVARIANCE_TYPE_UNKNOWN (node uses gnss.pos_stddev_fallback_m)")


if __name__ == "__main__":
    main()
