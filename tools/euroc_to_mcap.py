#!/usr/bin/env python3
"""EuRoC MAV (ASL format, <sequence>.zip) -> an mcap for drivers/euroc_mcap_driver.

    source /opt/ros/humble/setup.bash
    python3 tools/euroc_to_mcap.py machine_hall.zip bags/MH_01_easy.mcap --sequence MH_01_easy
    python3 tools/euroc_to_mcap.py MH_01_easy.zip bags/MH_01_easy.mcap

The input is the EuRoC MAV dataset as ETH Research Collection gives it (DOI 10.3929/ethz-b-000690084): one of
machine_hall.zip, vicon_room1.zip, vicon_room2.zip, whose <sequence>/<sequence>.zip (the ASL format) --sequence names,
or such a sequence's zip itself. The sequence's zip is copied out to a temporary file; nothing else is extracted. The topics are the ones the driver reads:
  /cam0/camera_info, /cam1/camera_info   plumb_bob (radial-tangential, d = k1 k2 p1 p2) from mav0/camN/sensor.yaml,
                                         at the first stamp
  /tf_static                             body -> cam0, cam1 (sensor.yaml's T_BS), body -> imu0 (identity: the body is
                                         the IMU)
  /imu0                                  sensor_msgs/Imu from mav0/imu0/data.csv
  /cam0, /cam1 image_raw/compressed      the PNG files as they are (8-bit grey)
  /groundtruth/pose                      mav0/state_groundtruth_estimate0/data.csv: the body in the world
Every stamp is the sensor's (header, log and publish time alike), messages in time order. The file is plain mcap
(no chunks, no index, no compression): the driver reads it linearly.

The IMU noise is not in the bag: the driver's parameters default to EuRoC's (params/euroc_mcap_driver_params.hpp; mav0/imu0/
sensor.yaml, printed at the end).
"""
import argparse
import os
import shutil
import sys
import tempfile
import zipfile

import numpy as np
import yaml
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import CameraInfo, CompressedImage, Imu

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from tumvi_to_mcap import Mcap, stamp, tf_static  # noqa: E402  the writer and the transforms are the same


def read_csv(z, name):
    rows = []
    for line in z.read(name).decode().splitlines():
        if line.startswith("#") or not line.strip():
            continue
        rows.append([x.strip() for x in line.split(",")])
    return rows


def camera_info(sensor, frame, ns):
    m = CameraInfo()
    m.header.stamp, m.header.frame_id = stamp(ns), frame
    m.width, m.height = sensor["resolution"]
    fx, fy, cx, cy = sensor["intrinsics"]
    if sensor["distortion_model"] != "radial-tangential":
        sys.exit(f"{frame}: distortion model {sensor['distortion_model']}, not radial-tangential")
    m.distortion_model = "plumb_bob"
    m.d = [float(x) for x in sensor["distortion_coefficients"]]
    m.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    m.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    m.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("zip")
    ap.add_argument("out")
    ap.add_argument("--sequence", help="the sequence in a dataset zip, e.g. MH_01_easy")
    args = ap.parse_args()

    z = zipfile.ZipFile(args.zip)
    names = set(z.namelist())
    if not any(n.endswith("mav0/imu0/data.csv") for n in names):  # a dataset's zip: its sequences are zips
        inner = sorted(n for n in names if n.endswith(".zip") and not os.path.basename(n).startswith("._"))
        pick = [n for n in inner if os.path.basename(n) == f"{args.sequence}.zip"]
        if not pick:
            sys.exit(f"{args.zip}: name a sequence with --sequence: " +
                     ", ".join(os.path.basename(n)[:-4] for n in inner))
        tmp = tempfile.NamedTemporaryFile(suffix=".zip")
        print(f"copying {pick[0]} out to {tmp.name}", file=sys.stderr)
        with z.open(pick[0]) as src:
            shutil.copyfileobj(src, tmp, 16 << 20)
        tmp.flush()
        z = zipfile.ZipFile(tmp.name)
        names = set(z.namelist())
    root = next(n for n in names if n.endswith("mav0/imu0/data.csv")).rsplit("mav0/", 1)[0]
    sensor = {k: yaml.safe_load(z.read(f"{root}mav0/{k}/sensor.yaml")) for k in ("cam0", "cam1", "imu0")}
    T_body_cam = [np.array(sensor[f"cam{i}"]["T_BS"]["data"], dtype=float).reshape(4, 4) for i in (0, 1)]

    cams = [read_csv(z, f"{root}mav0/cam{i}/data.csv") for i in (0, 1)]
    imu = read_csv(z, f"{root}mav0/imu0/data.csv")
    gt = read_csv(z, f"{root}mav0/state_groundtruth_estimate0/data.csv")

    events = []   # (t_ns, order, kind, payload)
    for i, rows in enumerate(cams):
        for t, fn in rows:
            events.append((int(t), 2, "img", (i, f"{root}mav0/cam{i}/data/{fn}")))
    for r in imu:
        events.append((int(r[0]), 1, "imu", [float(x) for x in r[1:7]]))
    for r in gt:
        events.append((int(r[0]), 3, "gt", [float(x) for x in r[1:8]]))
    events.sort(key=lambda e: (e[0], e[1], str(e[3][0]) if e[2] == "img" else ""))
    t0 = min(e[0] for e in events)

    out = Mcap(args.out, "orb_slam3_fw/euroc-converter")
    out.write("/cam0/camera_info", "sensor_msgs/msg/CameraInfo", camera_info(sensor["cam0"], "cam0", t0), t0)
    out.write("/cam1/camera_info", "sensor_msgs/msg/CameraInfo", camera_info(sensor["cam1"], "cam1", t0), t0)
    out.write("/tf_static", "tf2_msgs/msg/TFMessage", tf_static(T_body_cam[0], T_body_cam[1], t0), t0)

    n_img = 0
    for t, _, kind, p in events:
        if kind == "imu":
            m = Imu()
            m.header.stamp, m.header.frame_id = stamp(t), "imu0"
            m.orientation.w = 1.0
            m.orientation_covariance = [99999.9, 0.0, 0.0, 0.0, 99999.9, 0.0, 0.0, 0.0, 99999.9]
            m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z = p[0:3]
            m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z = p[3:6]
            out.write("/imu0", "sensor_msgs/msg/Imu", m, t)
        elif kind == "gt":
            m = PoseStamped()
            m.header.stamp, m.header.frame_id = stamp(t), "world"
            m.pose.position.x, m.pose.position.y, m.pose.position.z = p[0:3]
            m.pose.orientation.w, m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z = p[3:7]
            out.write("/groundtruth/pose", "geometry_msgs/msg/PoseStamped", m, t)
        else:
            i, name = p
            m = CompressedImage()
            m.header.stamp, m.header.frame_id = stamp(t), f"cam{i}"
            m.format = "png"
            m.data = z.read(name)
            out.write(f"/cam{i}/image_raw/compressed", "sensor_msgs/msg/CompressedImage", m, t)
            n_img += 1
            if n_img % 1000 == 0:
                print(f"  {n_img} images, t {1e-9 * (t - t0):.1f} s", file=sys.stderr)
    out.close()
    s = sensor["imu0"]
    print(f"{args.out}: {out.n} messages ({n_img} images, {len(imu)} IMU, {len(gt)} ground truth), "
          f"{1e-9 * (events[-1][0] - t0):.1f} s")
    print("IMU noise (mav0/imu0/sensor.yaml), the driver's defaults:")
    print(f"  gyro_noise: {s['gyroscope_noise_density']}\n  gyro_walk: {s['gyroscope_random_walk']}\n"
          f"  accel_noise: {s['accelerometer_noise_density']}\n  accel_walk: {s['accelerometer_random_walk']}")


if __name__ == "__main__":
    main()
