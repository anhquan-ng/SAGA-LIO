#!/usr/bin/env python3
"""Write RTK positions as a num,t,x,y,z,qx,qy,qz,qw CSV.

x, y, z are local ENU metres from the first accepted fix. A single antenna gives
no attitude, so the quaternion is always the identity placeholder: use the file
for position comparison only.

Online (with rtk_nmea_node.py running):
  python3 tools/recording/rtk_to_csv.py --output rtk.csv
From a recorded bag:
  python3 tools/recording/rtk_to_csv.py --bag rtk_walk_xxx --output rtk.csv
"""
import argparse
import math
import sys

import rclpy
from nmea_msgs.msg import Sentence
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

WGS84_A = 6378137.0
WGS84_E2 = 6.69437999014e-3
HEADER = 'num,t,x,y,z,qx,qy,qz,qw\n'


def to_degrees(value, hemisphere):
    """Convert NMEA (d)ddmm.mmmm to signed decimal degrees."""
    dot = value.index('.')
    degrees = float(value[:dot - 2]) + float(value[dot - 2:]) / 60.0
    return -degrees if hemisphere in ('S', 'W') else degrees


def geodetic_to_ecef(lat_deg, lon_deg, height):
    lat, lon = math.radians(lat_deg), math.radians(lon_deg)
    sin_lat, cos_lat = math.sin(lat), math.cos(lat)
    radius = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat ** 2)
    return (
        (radius + height) * cos_lat * math.cos(lon),
        (radius + height) * cos_lat * math.sin(lon),
        (radius * (1.0 - WGS84_E2) + height) * sin_lat,
    )


class EnuFrame:
    def __init__(self, lat_deg, lon_deg, height):
        self.origin = geodetic_to_ecef(lat_deg, lon_deg, height)
        lat, lon = math.radians(lat_deg), math.radians(lon_deg)
        self.sin_lat, self.cos_lat = math.sin(lat), math.cos(lat)
        self.sin_lon, self.cos_lon = math.sin(lon), math.cos(lon)

    def from_geodetic(self, lat_deg, lon_deg, height):
        ecef = geodetic_to_ecef(lat_deg, lon_deg, height)
        dx, dy, dz = (a - b for a, b in zip(ecef, self.origin))
        east = -self.sin_lon * dx + self.cos_lon * dy
        north = (-self.sin_lat * self.cos_lon * dx
                 - self.sin_lat * self.sin_lon * dy + self.cos_lat * dz)
        up = (self.cos_lat * self.cos_lon * dx
              + self.cos_lat * self.sin_lon * dy + self.sin_lat * dz)
        return east, north, up


class CsvWriter:
    def __init__(self, path, qualities):
        # Ground truth cannot be measured again, so never overwrite an old run.
        try:
            self.stream = open(path, 'x', encoding='utf-8')
        except FileExistsError:
            sys.exit(f'{path} already exists, choose another --output name')
        self.stream.write(HEADER)
        self.qualities = qualities
        self.frame = None
        self.count = 0
        self.seen = 0
        self.last_quality = '-'

    def add(self, msg):
        fields = msg.sentence.split('*')[0].split(',')
        if not fields[0].endswith('GGA') or len(fields) < 12:
            return
        self.seen += 1
        self.last_quality = fields[6] or '0'
        if not fields[6] or int(fields[6]) not in self.qualities:
            return
        if not fields[2] or not fields[4] or not fields[9]:
            return
        lat = to_degrees(fields[2], fields[3])
        lon = to_degrees(fields[4], fields[5])
        # GGA altitude is above the geoid; add the separation for WGS84 height.
        height = float(fields[9]) + float(fields[11] or 0.0)
        if self.frame is None:
            self.frame = EnuFrame(lat, lon, height)
        east, north, up = self.frame.from_geodetic(lat, lon, height)
        self.count += 1
        stamp = msg.header.stamp
        # Flushed per row so an interrupted run keeps everything measured so far.
        self.stream.write(
            f'{self.count},{stamp.sec}.{stamp.nanosec:09d},'
            f'{east:.15f},{north:.15f},{up:.15f},'
            '0.000000000000000,0.000000000000000,'
            '0.000000000000000,1.000000000000000\n')
        self.stream.flush()

    def close(self):
        self.stream.close()


def convert_bag(bag, writer):
    import rosbag2_py
    from rclpy.serialization import deserialize_message

    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    while reader.has_next():
        topic, data, _ = reader.read_next()
        if topic == '/nmea_sentence':
            writer.add(deserialize_message(data, Sentence))


def run_online(writer):
    rclpy.init()
    node = Node('rtk_to_csv')
    node.create_subscription(Sentence, 'nmea_sentence', writer.add, 100)
    node.get_logger().info('Waiting for /nmea_sentence, Ctrl+C to stop')

    def report():
        status = (f'GGA received {writer.seen}, rows written {writer.count}, '
                  f'last quality {writer.last_quality} (4 = RTK Fixed)')
        if writer.count:
            node.get_logger().info(status)
        else:
            node.get_logger().warning(f'NO ROWS YET: {status}')

    node.create_timer(5.0, report)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--output', required=True)
    parser.add_argument('--bag', help='convert this bag instead of listening live')
    parser.add_argument('--quality', type=int, nargs='+', default=[4],
                        help='GGA fix qualities to keep (default: 4, RTK Fixed)')
    args = parser.parse_args()

    writer = CsvWriter(args.output, set(args.quality))
    try:
        if args.bag:
            convert_bag(args.bag, writer)
        else:
            run_online(writer)
    finally:
        writer.close()
    print(f'{writer.count} rows written to {args.output}', file=sys.stderr)
    if writer.count == 0:
        print(f'WARNING: no usable fix in {writer.seen} GGA sentences, '
              f'last quality {writer.last_quality}', file=sys.stderr)


if __name__ == '__main__':
    main()
