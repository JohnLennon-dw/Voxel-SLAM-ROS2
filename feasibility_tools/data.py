"""Inspect every selected sensor record. Write one temporary ROS 2 bag when needed."""
import hashlib
import json
from pathlib import Path
import shutil
import sqlite3
import sys
from contextlib import ExitStack
from dataclasses import dataclass

import numpy as np
import rosbag2_py as rb
from rclpy.serialization import deserialize_message, serialize_message
from sensor_msgs.msg import Imu, PointCloud2, PointField
from livox_ros_driver2.msg import CustomMsg
import yaml

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "datasets"
RESULTS = ROOT / "feasibility_results"
TEMP = ROOT / "feasibility_tmp"
GIB = 1024**3
IILABS = DATA / "iilabs_parallel/iilabs3d_dataset/benchmark/livox_mid-360"
PC2 = "sensor_msgs/msg/PointCloud2"
IMU = "sensor_msgs/msg/Imu"
LIVOX_FIELDS = [
    ("x", 0, 7, 1), ("y", 4, 7, 1), ("z", 8, 7, 1),
    ("intensity", 12, 7, 1), ("tag", 16, 2, 1), ("line", 17, 2, 1),
    ("timestamp", 18, 8, 1),
]
DTYPES = {2: "u1", 7: "<f4", 8: "<f8"}
POINT_DTYPE = np.dtype([(name, DTYPES[kind]) for name, _, kind, _ in LIVOX_FIELDS])


@dataclass(frozen=True)
class Dataset:
    source: Path
    lidar: str
    imu: str
    calibration: Path | None = None
    reference: Path | None = None


def dataset(key):
    if key == "driving":
        bag = DATA / "mid360_driving/rosbag2_2024_04_16-14_17_01"
        return Dataset(bag, "/livox/lidar", "/livox/imu")
    if key == "m2td_dl_gv_01":
        folder = DATA / "m2td/DL-GV-01"
        return Dataset(folder / "DL_GV_01", "/livox/mid360", "/livox/imu_mid",
                       folder / "calibration.yaml", folder / "ground_truth.txt")
    folder = IILABS / key.split("/")[1]
    return Dataset(next(folder.glob("*.bag")), "/eve/lidar3d", "/eve/livox/imu",
                   IILABS / "calib_livox_mid-360.yaml", folder / "ground_truth.tum")


def sha(file):
    hasher = hashlib.sha256()
    with file.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024**2), b""):
            hasher.update(block)
    return hasher.hexdigest()


def fingerprint(file):
    stat = file.stat()
    return {"path": str(file), "bytes": stat.st_size, "mtime_ns": stat.st_mtime_ns,
            "sha256": sha(file)}


def write_json(file, obj):
    temporary = file.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(obj, indent=2, ensure_ascii=False, allow_nan=False) + "\n")
    temporary.replace(file)


def stamp(msg):
    return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec


def describe(values):
    if not len(values):
        return None
    return dict(zip(("min", "median", "p95", "max"),
                    np.percentile(values, [0, 50, 95, 100]).tolist()))


def ros2_records(path, topics):
    with sqlite3.connect(next(path.glob("*.db3")).as_uri() + "?mode=ro&immutable=1", uri=True) as db:
        yield from db.execute("""
            SELECT t.name, t.type, m.timestamp, m.data FROM messages m JOIN topics t
            ON m.topic_id=t.id WHERE t.name IN (?, ?) ORDER BY m.timestamp, m.id
        """, topics)


def ros1_records(path, topics, transforms):
    from rosbags.highlevel import AnyReader
    with AnyReader([path]) as reader:
        for connection, _, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic == "/tf_static"]):
            msg = reader.deserialize(raw, connection.msgtype)
            for tr in msg.transforms:
                if tr.child_frame_id not in {"eve/lidar3d", "livox_frame"}:
                    continue
                t, q = tr.transform.translation, tr.transform.rotation
                transforms.append([tr.header.frame_id, tr.child_frame_id,
                                   [t.x, t.y, t.z, q.x, q.y, q.z, q.w]])
        for connection, time, raw in reader.messages(
                connections=[c for c in reader.connections if c.topic in topics]):
            yield (connection.topic, connection.msgtype, time,
                   reader.typestore.ros1_to_cdr(raw, connection.msgtype))


def custom_as_pc2(raw):
    # SDK1 and SDK2 CustomMsg have the same CDR member layout. Deserialize
    # with the installed SDK2 definition, keeping every point and measurement.
    msg = deserialize_message(raw, CustomMsg)
    header_ns = stamp(msg)
    if msg.point_num != len(msg.points) or not msg.point_num:
        raise ValueError("Inconsistent CustomMsg point count")
    points = np.fromiter(((p.x, p.y, p.z, p.reflectivity, p.tag, p.line,
                           msg.timebase + p.offset_time) for p in msg.points), POINT_DTYPE,
                         count=msg.point_num)
    cloud = PointCloud2(header=msg.header, height=1, width=msg.point_num,
        fields=[PointField(name=name, offset=offset, datatype=kind, count=count)
                for name, offset, kind, count in LIVOX_FIELDS],
        is_bigendian=False, point_step=POINT_DTYPE.itemsize,
        row_step=msg.point_num * POINT_DTYPE.itemsize, data=points.view("u1"),
        is_dense=False)
    return cloud, header_ns - msg.timebase


def column(msg, field, dtype):
    return np.ndarray((msg.height, msg.width), dtype, buffer=msg.data,
                      offset=field, strides=(msg.row_step, msg.point_step)).ravel()


def reference_info(path):
    if path is None:
        return None
    poses = np.loadtxt(path, ndmin=2)
    gaps = np.flatnonzero(np.diff(poses[:, 0]) > .1) if path.suffix == ".tum" else np.flatnonzero(np.diff(poses[:, 0]) > .25)
    return {"rows": len(poses), "first_s": poses[0, 0], "last_s": poses[-1, 0],
            "finite": bool(np.isfinite(poses).all()),
            "nonmonotonic": int((np.diff(poses[:, 0]) <= 0).sum()),
            "gaps": [[float(poses[i, 0]), float(poses[i+1, 0]), float(poses[i+1, 0]-poses[i, 0])] for i in gaps]}


def calibration(key, path):
    if path is None:
        tf = np.eye(4)
        tf[:3, 3] = [-0.011, -0.02329, 0.04412]
        return tf, None, "仓库 MID-360 Driving 名义外参"
    content = yaml.safe_load(path.read_text().replace("%YAML:1.0", ""))
    if key.startswith("m2td"):
        tf = np.array(content["extrinsic"]["T_midimu_from_midlidar"]).reshape(4, 4)
        return tf, None, "文件注释定义 p_mid_imu = R p_mid_lidar + t"
    base_lidar = np.array(content["lidar3d"]["T_b"])
    base_imu = np.array(content["livox_imu"]["T_b"])
    return np.linalg.inv(base_imu) @ base_lidar, np.linalg.inv(base_imu), "标定 T_b；参考轨迹主体为机器人 base_link"


def prepare(key):
    ds = dataset(key)
    output = RESULTS / key
    output.mkdir(parents=True, exist_ok=True)
    ros1 = ds.source.is_file()
    custom = key.startswith("m2td")
    materials = ([ds.source] if ros1 else sorted((*ds.source.glob("*.db3"), ds.source/"metadata.yaml")))
    materials.extend(path for path in (ds.calibration, ds.reference) if path)
    bag = TEMP / "converted_bags" / key.split("/")[-1] if ros1 or custom else ds.source
    info_file = output / "dataset_info.json"
    if info_file.exists() and (bag / "metadata.yaml").exists():
        info = json.loads(info_file.read_text())
        if all(Path(f["path"]).stat().st_size == f["bytes"]
               and Path(f["path"]).stat().st_mtime_ns == f["mtime_ns"] for f in info["original_files"]):
            if all(Path(f["path"]).stat().st_size == f["bytes"]
                   and Path(f["path"]).stat().st_mtime_ns == f["mtime_ns"] for f in info["replay_files"]):
                return info
    if (ros1 or custom) and bag.exists():
        raise RuntimeError(f"Conversion destination already exists: {bag}")
    source_files = [fingerprint(file) for file in materials]
    tf, body, basis = calibration(key, ds.calibration)
    if not np.allclose(tf[:3, :3] @ tf[:3, :3].T, np.eye(3), atol=1e-6) or not np.isclose(np.linalg.det(tf[:3, :3]), 1):
        raise RuntimeError("Invalid LiDAR-to-IMU transform")
    # Canonical topic names preserve the Baseline's /livox/imu scaling.
    out_names = {ds.lidar: "/livox/lidar", ds.imu: "/livox/imu"}
    types, frames, layouts, transforms = set(), set(), set(), []
    imu, lidar, discrepancies = [], [], []
    invalid_xyz = invalid_time = time_inversions = usable_points = 0
    prev_end = -np.inf
    record_hashes = {topic: hashlib.sha256() for topic in out_names.values()}
    writer = None
    if ros1 or custom:
        original_bytes = materials[0].stat().st_size
        if shutil.disk_usage(TEMP).free - original_bytes * 1.25 < 10 * GIB:
            raise RuntimeError("预计转换后可用空间低于 10 GiB")
        bag.parent.mkdir(parents=True, exist_ok=True)
        writer = rb.SequentialWriter()
        writer.open(rb.StorageOptions(uri=str(bag), storage_id="sqlite3"), rb.ConverterOptions("", ""))
        for name, kind in (("/livox/lidar", PC2), ("/livox/imu", IMU)):
            writer.create_topic(rb.TopicMetadata(name=name, type=kind, serialization_format="cdr"))
    records = (ros1_records(ds.source, tuple(out_names), transforms) if ros1
               else ros2_records(ds.source, tuple(out_names)))
    for topic, kind, storage, raw in records:
        types.add((topic, kind))
        if topic == ds.imu:
            msg = deserialize_message(raw, Imu)
            a, g = msg.linear_acceleration, msg.angular_velocity
            imu.append((stamp(msg), storage, a.x, a.y, a.z, g.x, g.y, g.z))
        else:
            if custom:
                msg, discrepancy = custom_as_pc2(raw)
                discrepancies.append(discrepancy)
                raw = serialize_message(msg)
            else:
                msg = deserialize_message(raw, PointCloud2)
            layout = tuple((f.name, f.offset, f.datatype, f.count) for f in msg.fields)
            layouts.add((msg.point_step, msg.is_bigendian, layout))
            if msg.is_bigendian or layout != tuple(LIVOX_FIELDS):
                raise ValueError(f"Unexpected PointCloud2 layout: {layout}")
            ns = column(msg, 18, "<f8")
            xyz = np.column_stack([column(msg, off, "<f4") for off in (0, 4, 8)])
            intensity = column(msg, 12, "<f4")
            finite = np.isfinite(ns)
            valid_xyz = np.isfinite(xyz).all(axis=1) & np.isfinite(intensity)
            invalid_time += int((~finite).sum())
            invalid_xyz += int((~valid_xyz).sum())
            time_inversions += int((np.diff(ns[finite]) < 0).sum())
            header = stamp(msg)
            start = max(float(header), prev_end)
            end = ns[finite].max()
            sampled = np.arange(len(ns)) % 3 == 0
            keep = finite & valid_xyz & sampled & (ns >= start) & ((xyz*xyz).sum(axis=1) > .25)
            usable_points += int(keep.sum())
            baseline_end = start*1e-9 + float(np.float32((ns[keep].max()-start)*1e-9)) if keep.any() else -1.0
            lidar.append((header, storage, ns[finite].min(), end, len(ns), start, baseline_end))
            prev_end = end
        frames.add((topic, msg.header.frame_id))
        if writer:
            name = out_names[topic]
            handle = record_hashes[name]
            handle.update(int(storage).to_bytes(8,"little"))
            handle.update(raw)
            writer.write(name, raw, storage)
            if len(lidar) % 100 == 0 and shutil.disk_usage(TEMP).free < 10 * GIB:
                raise RuntimeError("转换触及 10 GiB 空间下限")
    del writer

    if ros1 or custom:
        copies = {name: hashlib.sha256() for name in record_hashes}
        for name, _, storage, raw in ros2_records(bag, tuple(copies)):
            copies[name].update(int(storage).to_bytes(8, "little"))
            copies[name].update(raw)
        if any(h.digest() != copies[name].digest() for name, h in record_hashes.items()):
            raise RuntimeError("写入与读回的 CDR 摘要不一致")
    headers = np.array([r[0] for r in imu], dtype=np.int64)
    imu_diffs = np.diff(headers) / 1e6
    measurements = np.array([m[2:] for m in imu])
    accel = np.linalg.norm(measurements[:, :3], axis=1)
    gyro = np.linalg.norm(measurements[:, 3:], axis=1)
    lh, storage, lo, end, sizes, start, baseline = np.array(lidar).T
    def unmatched(a, b):
        left = np.searchsorted(headers, a.astype(np.int64), side="right") - 1
        right = np.searchsorted(headers, b.astype(np.int64), side="right")
        return np.flatnonzero((left < 0) | (right >= len(headers))).tolist()
    gaps = np.flatnonzero(imu_diffs > 20)
    info = {
        "dataset": key, "original_bag": str(ds.source), "original_files": source_files,
        "source_format": "ROS1 bag" if ros1 else "ROS2 SQLite3",
        "replay_bag": str(bag), "replay_files": [fingerprint(p) for p in sorted((*bag.glob("*.db3"), bag/"metadata.yaml"))] if bag != ds.source else source_files[:2],
        "source_topics_types": sorted(types), "frame_ids": sorted(frames),
        "static_sensor_transforms_from_bag": transforms, "layouts": sorted(layouts),
        "replay_topics": ["/livox/lidar", "/livox/imu"],
        "conversion": ("ROS1 selected records to ROS2 CDR, same record times, header stamps and point bytes" if ros1
                       else "CustomMsg SDK2 layout decoded from CDR; timebase + offset_time (ns) mapped to FLOAT64 absolute ns (epoch rounding ≤128 ns)" if custom else None),
        "roundtrip_cdr_and_record_time_sha256": {k:v.hexdigest() for k,v in record_hashes.items()} if bag != ds.source else None,
        "lidar_frames": len(lidar), "imu_messages": len(imu), "raw_points": int(sizes.sum()),
        "raw_data_duration_s": (max(imu[-1][1], lidar[-1][1])-min(imu[0][1], lidar[0][1]))*1e-9,
        "finite_xyz_and_intensity_failures": invalid_xyz, "nonfinite_point_times": invalid_time,
        "point_time_inversions": time_inversions, "usable_points_after_stride_and_blind": usable_points,
        "point_time": "PointCloud2 timestamp FLOAT64, absolute ns", "imu_acceleration_unit": "g" if .75 < np.median(accel) < 1.25 else None,
        "imu_angular_velocity_unit": "rad/s",
        "imu_acc_norm": describe(accel), "imu_gyro_norm": describe(gyro),
        "imu_nonfinite_records": int((~np.isfinite(measurements).all(axis=1)).sum()),
        "header_minus_custom_timebase_ns": describe(discrepancies),
        "imu_header_period_ms": describe(imu_diffs), "imu_time_regressions": int((imu_diffs <= 0).sum()),
        "imu_gap_intervals_over_20ms": [[int(headers[i]),int(headers[i+1]),float(imu_diffs[i])] for i in gaps],
        "scan_period_ms": describe(np.diff(lh)/1e6), "lidar_time_regressions": int((np.diff(lh) <= 0).sum()),
        "first_point_minus_header_ms": describe((lo-lh)/1e6),
        "last_point_minus_header_ms": describe((end-lh)/1e6),
        "scan_span_ms": describe((end-lo)/1e6),
        "inter_scan_point_gap_ms": describe((lo[1:]-end[:-1])/1e6),
        "scan_overlap_count_nominal": int((lh[1:] < end[:-1]).sum()),
        "scan_overlap_count_over_1ms": int((end[:-1]-lh[1:] > 1e6).sum()),
        "unbracketed_raw_scans": unmatched(lo, end),
        "unbracketed_corrected_scans": unmatched(start, end),
        "unbracketed_baseline_scans": unmatched(start, np.rint(baseline*1e9)),
        "first_lidar_header_ns": lidar[0][0], "last_lidar_header_ns": lidar[-1][0],
        "first_imu_header_ns": int(headers[0]), "last_imu_header_ns": int(headers[-1]),
        "T_imu_from_lidar": tf.tolist(), "T_imu_from_base_link": body.tolist() if body is not None else None,
        "calibration_basis": basis,
        "reference": reference_info(ds.reference), "reference_path": str(ds.reference) if ds.reference else None,
    }
    np.savetxt(output / "scan_times.csv", np.column_stack((lh*1e-9, baseline, end*1e-9)),
               fmt="%.9f", delimiter=",", header="lidar_header_s,baseline_scan_end_s,corrected_scan_end_s", comments="")
    write_json(info_file, info)
    return info


if __name__ == "__main__":
    info = prepare(sys.argv[1])
    fields = ("dataset", "lidar_frames", "imu_messages", "imu_acc_norm", "unbracketed_raw_scans",
              "unbracketed_baseline_scans", "unbracketed_corrected_scans", "scan_overlap_count_over_1ms",
              "imu_gap_intervals_over_20ms")
    print(json.dumps({k:info[k] for k in fields}))
