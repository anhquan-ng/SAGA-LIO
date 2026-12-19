#!/usr/bin/env python3
"""Normalize Velodyne per-point time to an offset from the scan start.

Some ROS 2 Velodyne bags stamp the cloud near the scan end and store point
times as roughly [-scan_period, 0].  FAST-LIO expects a scan-start header and
non-negative point offsets.  This relay changes both representations while
preserving each point's absolute acquisition time:

    new_stamp = old_stamp + min(point.time)
    new_time  = old_time - min(point.time)
"""

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2


class VelodyneTimeNormalizer(Node):
    def __init__(self) -> None:
        super().__init__("velodyne_time_normalizer")
        self.declare_parameter("input_topic", "/velodyne_points")
        self.declare_parameter("output_topic", "/velodyne_points_corrected")
        input_topic = self.get_parameter("input_topic").value
        output_topic = self.get_parameter("output_topic").value
        # Bag playback may publish in bursts. Buffer several seconds here so
        # the Python point-time rewrite does not silently drop incoming scans.
        relay_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=512,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.publisher = self.create_publisher(
            PointCloud2, output_topic, relay_qos)
        self.subscription = self.create_subscription(
            PointCloud2, input_topic, self.callback, relay_qos)
        self.count = 0
        self.get_logger().info(f"Relaying {input_topic} -> {output_topic}")

    @staticmethod
    def shifted_stamp(stamp: Time, shift_seconds: float) -> Time:
        total_ns = (
            int(stamp.sec) * 1_000_000_000
            + int(stamp.nanosec)
            + int(round(shift_seconds * 1_000_000_000))
        )
        result = Time()
        result.sec, result.nanosec = divmod(total_ns, 1_000_000_000)
        return result

    def callback(self, source: PointCloud2) -> None:
        time_field = next((field for field in source.fields if field.name == "time"), None)
        if time_field is None or time_field.datatype != 7 or time_field.count != 1:
            self.get_logger().error(
                "PointCloud2 requires a scalar FLOAT32 field named 'time'",
                throttle_duration_sec=5.0)
            return

        point_count = int(source.width) * int(source.height)
        if point_count == 0:
            self.publisher.publish(source)
            return

        output = PointCloud2()
        output.header = source.header
        output.height = source.height
        output.width = source.width
        output.fields = source.fields
        output.is_bigendian = source.is_bigendian
        output.point_step = source.point_step
        output.row_step = source.row_step
        output.is_dense = source.is_dense
        output.data = bytearray(source.data)

        dtype = ">f4" if source.is_bigendian else "<f4"
        times = np.ndarray(
            shape=(point_count,), dtype=dtype, buffer=output.data,
            offset=time_field.offset, strides=(source.point_step,))
        finite = np.isfinite(times)
        if not finite.any():
            self.get_logger().warning(
                "Cloud contains no finite point timestamps",
                throttle_duration_sec=5.0)
            return

        minimum = float(np.min(times[finite]))
        maximum = float(np.max(times[finite]))
        # Already in FAST-LIO's expected representation.
        if minimum >= -1.0e-6:
            self.publisher.publish(source)
            return

        times[finite] -= minimum
        output.header.stamp = self.shifted_stamp(source.header.stamp, minimum)
        self.publisher.publish(output)

        self.count += 1
        if self.count == 1 or self.count % 100 == 0:
            self.get_logger().info(
                f"scan={self.count}: time [{minimum:.6f}, {maximum:.6f}] s -> "
                f"[0, {maximum - minimum:.6f}] s")


def main() -> None:
    rclpy.init()
    node = VelodyneTimeNormalizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
