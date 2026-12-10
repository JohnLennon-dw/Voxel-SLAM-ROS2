#!/usr/bin/env python3
"""Offline ROS1/ROS2 Livox CustomMsg -> native Humble ROS2 driver2 bag.
Only explicitly selected LiDAR and IMU topics are copied. Source is read-only.
Requires ROS2 Humble, livox_ros_driver2, and rosbags (Python 3.10).
"""
import argparse
import json
import math
from pathlib import Path

SUPPORTED = {
    "livox_ros_driver/msg/CustomMsg",
    "livox_interfaces/msg/CustomMsg",
    "livox_ros2_driver/msg/CustomMsg",
    "livox_ros_driver2/msg/CustomMsg",
}
NS = 1_000_000_000

def stamp_ns(header):
    stamp = header.stamp
    sec, nsec = int(stamp.sec), int(stamp.nanosec)
    if sec < 0 or not 0 <= nsec < NS:
        raise ValueError("invalid header timestamp")
    return sec * NS + nsec

def validate_cloud(msg, tolerance, max_scan_ns):
    header = stamp_ns(msg.header)
    base = int(msg.timebase)
    count = int(msg.point_num)
    if count <= 0 or count != len(msg.points):
        raise ValueError("point_num mismatch or empty cloud")
    if abs(header - base) > tolerance:
        raise ValueError(f"header/timebase mismatch: {header-base} ns")
    duration = max(int(p.offset_time) for p in msg.points)
    if duration <= 0 or duration > max_scan_ns:
        raise ValueError(f"invalid scan duration: {duration} ns")
    return header, duration

def copy_header(src, dst):
    dst.stamp.sec = int(src.stamp.sec)
    dst.stamp.nanosec = int(src.stamp.nanosec)
    dst.frame_id = str(src.frame_id)

def copy_vector(src, dst, fields):
    for field in fields:
        setattr(dst, field, float(getattr(src, field)))

def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("source", type=Path, help="ROS1 .bag or ROS2 bag directory")
    ap.add_argument("destination", type=Path, help="new ROS2 SQLite bag directory")
    ap.add_argument("--lidar-topic", default="/livox/lidar")
    ap.add_argument("--imu-topic", default="/livox/imu")
    ap.add_argument("--timebase-tolerance-ns", type=int, default=1000)
    ap.add_argument("--max-scan-s", type=float, default=0.11)
    args = ap.parse_args()
    if args.destination.exists():
        ap.error("destination must not exist")
    if not args.source.exists() or args.lidar_topic == args.imu_topic:
        ap.error("source not found or duplicate topic selection")
    if not 0 <= args.timebase_tolerance_ns <= 1000000 or not (
        math.isfinite(args.max_scan_s) and args.max_scan_s > 0
    ):
        ap.error("invalid validation limits")
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    import rosbag2_py
    from rclpy.serialization import serialize_message
    from livox_ros_driver2.msg import CustomMsg, CustomPoint
    from sensor_msgs.msg import Imu
    stats = {"lidar":0, "imu":0, "max_scan_ns":0, "max_header_timebase_error_ns":0,
             "max_imu_gap_ns":0, "max_frame_overlap_ns":0}
    prev_lidar = prev_imu = prev_end = None
    # Use a temporary sibling. Rename only after a complete, validated write.
    partial = args.destination.with_name(args.destination.name+".partial")
    if partial.exists():
        ap.error(f"partial output already exists: {partial}")
    args.destination.parent.mkdir(parents=True, exist_ok=True)
    writer = None
    try:
        with AnyReader([args.source], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
            lidar = [c for c in reader.connections if c.topic == args.lidar_topic]
            imu = [c for c in reader.connections if c.topic == args.imu_topic]
            if not lidar or not imu or any(c.msgtype not in SUPPORTED for c in lidar) or any(
                c.msgtype != "sensor_msgs/msg/Imu" for c in imu
            ):
                raise ValueError("selected topics must be Livox CustomMsg and sensor_msgs/Imu")
            writer = rosbag2_py.SequentialWriter()
            writer.open(rosbag2_py.StorageOptions(uri=str(partial), storage_id="sqlite3"),
                        rosbag2_py.ConverterOptions("cdr","cdr"))
            for topic, typ in (("/livox/lidar","livox_ros_driver2/msg/CustomMsg"),
                               ("/livox/imu","sensor_msgs/msg/Imu")):
                writer.create_topic(rosbag2_py.TopicMetadata(name=topic,type=typ,
                    serialization_format="cdr",offered_qos_profiles=""))
            for conn, record_ns, raw in reader.messages(connections=lidar+imu):
                msg = reader.deserialize(raw, conn.msgtype)
                if conn.topic == args.lidar_topic:
                    t, duration = validate_cloud(msg,args.timebase_tolerance_ns,int(args.max_scan_s*NS))
                    if prev_lidar is not None and t <= prev_lidar:
                        raise ValueError("lidar timestamp regression")
                    if prev_end is not None:
                        stats["max_frame_overlap_ns"]=max(stats["max_frame_overlap_ns"],prev_end-t)
                    prev_lidar,prev_end=t,t+duration
                    out=CustomMsg()
                    copy_header(msg.header,out.header)
                    out.timebase=int(msg.timebase);out.point_num=int(msg.point_num)
                    out.lidar_id=int(msg.lidar_id);out.rsvd=[int(x) for x in msg.rsvd]
                    out.points=[CustomPoint(offset_time=int(p.offset_time),x=float(p.x),
                       y=float(p.y),z=float(p.z),reflectivity=int(p.reflectivity),
                       tag=int(p.tag),line=int(p.line)) for p in msg.points]
                    stats["lidar"]+=1
                    stats["max_scan_ns"]=max(stats["max_scan_ns"],duration)
                    stats["max_header_timebase_error_ns"]=max(stats["max_header_timebase_error_ns"],
                        abs(t-int(msg.timebase)))
                    topic="/livox/lidar"
                else:
                    t=stamp_ns(msg.header)
                    if prev_imu is not None:
                        if t<=prev_imu: raise ValueError("IMU timestamp regression")
                        stats["max_imu_gap_ns"]=max(stats["max_imu_gap_ns"],t-prev_imu)
                    prev_imu=t
                    out=Imu();copy_header(msg.header,out.header)
                    copy_vector(msg.orientation,out.orientation,("x","y","z","w"))
                    for name in ("angular_velocity","linear_acceleration"):
                        src=getattr(msg,name)
                        if not all(math.isfinite(float(getattr(src,k))) for k in ("x","y","z")):
                            raise ValueError("nonfinite IMU sample")
                        copy_vector(src,getattr(out,name),("x","y","z"))
                    for name in ("orientation_covariance","angular_velocity_covariance","linear_acceleration_covariance"):
                        setattr(out,name,[float(x) for x in getattr(msg,name)])
                    stats["imu"]+=1
                    topic="/livox/imu"
                writer.write(topic,serialize_message(out),int(record_ns))
            if not stats["lidar"] or not stats["imu"]:
                raise ValueError("empty selected stream")
        # Humble finalizes metadata when writer is destroyed.
        writer=None
        if not (partial/"metadata.yaml").is_file():
            raise RuntimeError("writer did not finalize metadata")
        (partial/"conversion_report.json").write_text(json.dumps(stats,indent=2)+"\n")
        partial.rename(args.destination)
        print(json.dumps(stats,indent=2))
    finally:
        writer=None

if __name__ == "__main__":
    main()
