#!/usr/bin/env python3
"""Merge MID70 and IMU bags and optionally repeat them with monotonic stamps."""

import argparse
from pathlib import Path

from rosbags.highlevel import AnyReader
from rosbags.rosbag2 import Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore


def shift_stamp(stamp, offset_ns: int) -> None:
    shifted = stamp.sec * 1_000_000_000 + stamp.nanosec + offset_ns
    stamp.sec, stamp.nanosec = divmod(shifted, 1_000_000_000)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--lidar", required=True, type=Path)
    parser.add_argument("--imu", required=True, type=Path)
    parser.add_argument("--imu-topic", required=True)
    parser.add_argument("--dst", required=True, type=Path)
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--gap", type=float, default=0.2)
    args = parser.parse_args()
    if args.repeats < 1 or args.gap < 0:
        parser.error("repeats must be positive and gap must be nonnegative")
    if args.dst.exists():
        raise SystemExit(f"Destination already exists: {args.dst}")

    typestore = get_typestore(Stores.ROS2_HUMBLE)
    custom_types = get_types_from_msg(
        "uint32 offset_time\nfloat32 x\nfloat32 y\nfloat32 z\n"
        "uint8 reflectivity\nuint8 tag\nuint8 line\n",
        "livox_ros_driver2/msg/CustomPoint",
    )
    custom_types.update(get_types_from_msg(
        "std_msgs/Header header\nuint64 timebase\nuint32 point_num\n"
        "uint8 lidar_id\nuint8[3] rsvd\nCustomPoint[] points\n",
        "livox_ros_driver2/msg/CustomMsg",
    ))
    typestore.register(custom_types)

    wanted = {"/livox/lidar", args.imu_topic}
    with AnyReader([args.lidar, args.imu], default_typestore=typestore) as reader, \
            Writer(args.dst, version=8) as writer:
        # Converted MCD bags contain definitions under the original ROS 1
        # package name while metadata uses livox_ros_driver2.
        reader.typestore.register(custom_types)
        selected = [c for c in reader.connections if c.topic in wanted]
        found = {c.topic for c in selected}
        if found != wanted:
            raise SystemExit(f"Missing topics: {sorted(wanted - found)}; found={sorted(found)}")

        outputs = {}
        for connection in selected:
            out_type = ("livox_ros_driver2/msg/CustomMsg"
                        if connection.topic == "/livox/lidar"
                        else "sensor_msgs/msg/Imu")
            outputs[(connection.topic, connection.msgtype)] = (
                writer.add_connection(connection.topic, out_type, typestore=typestore),
                out_type,
            )

        period_ns = reader.end_time - reader.start_time + round(args.gap * 1e9)
        for repetition in range(args.repeats):
            offset_ns = repetition * period_ns
            counts = {topic: 0 for topic in wanted}
            for connection, timestamp, rawdata in reader.messages(connections=selected):
                message = reader.deserialize(rawdata, connection.msgtype)
                shift_stamp(message.header.stamp, offset_ns)
                out_connection, out_type = outputs[(connection.topic, connection.msgtype)]
                writer.write(out_connection, timestamp + offset_ns,
                             typestore.serialize_cdr(message, out_type))
                counts[connection.topic] += 1
            print(f"repeat={repetition + 1}/{args.repeats} counts={counts}", flush=True)
    print(f"wrote={args.dst}")


if __name__ == "__main__":
    main()
