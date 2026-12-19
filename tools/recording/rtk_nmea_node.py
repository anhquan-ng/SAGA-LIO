#!/usr/bin/env python3
"""Publish NMEA from a serial RTK receiver as ROS 2 topics.

Topics:
  /fix            sensor_msgs/NavSatFix   one per GGA
  /nmea_sentence  nmea_msgs/Sentence      every valid raw sentence

NavSatFix cannot tell RTK Fixed from Float (both are GBAS), so the raw GGA in
/nmea_sentence is the record of the actual fix quality.

Run:
  python3 tools/recording/rtk_nmea_node.py --ros-args -p port:=/dev/ttyUSB0 -p baud:=115200
"""
import rclpy
import serial
from nmea_msgs.msg import Sentence
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import NavSatFix, NavSatStatus

# GGA quality -> NavSatStatus. 4 = RTK Fixed, 5 = RTK Float.
STATUS_BY_QUALITY = {
    1: NavSatStatus.STATUS_FIX,
    2: NavSatStatus.STATUS_SBAS_FIX,
    4: NavSatStatus.STATUS_GBAS_FIX,
    5: NavSatStatus.STATUS_GBAS_FIX,
}
GPS_AND_GLONASS = NavSatStatus.SERVICE_GPS | NavSatStatus.SERVICE_GLONASS


def checksum_ok(line):
    if not line.startswith('$') or '*' not in line:
        return False
    body, _, given = line[1:].partition('*')
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(given[:2], 16)
    except ValueError:
        return False


def to_degrees(value, hemisphere):
    """Convert NMEA (d)ddmm.mmmm to signed decimal degrees."""
    dot = value.index('.')
    degrees = float(value[:dot - 2]) + float(value[dot - 2:]) / 60.0
    return -degrees if hemisphere in ('S', 'W') else degrees


class RtkNmeaNode(Node):
    def __init__(self):
        super().__init__('rtk_nmea_node')
        self.port = self.declare_parameter('port', '/dev/ttyUSB0').value
        self.baud = self.declare_parameter('baud', 115200).value
        self.frame_id = self.declare_parameter('frame_id', 'gps').value
        self.fix_pub = self.create_publisher(NavSatFix, 'fix', 10)
        self.nmea_pub = self.create_publisher(Sentence, 'nmea_sentence', 10)
        # The receiver sends GGA before the GST of the same epoch, so a fix is
        # held until its GST arrives; the next GGA flushes it if none does.
        self.pending = None
        self.pending_utc = None

    def flush(self):
        if self.pending is not None:
            self.fix_pub.publish(self.pending)
            self.pending = None
            self.pending_utc = None

    def handle_gga(self, fields, stamp):
        self.flush()
        msg = NavSatFix()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.status.service = GPS_AND_GLONASS
        msg.position_covariance_type = NavSatFix.COVARIANCE_TYPE_UNKNOWN

        quality = int(fields[6] or 0)
        msg.status.status = STATUS_BY_QUALITY.get(quality, NavSatStatus.STATUS_NO_FIX)
        if msg.status.status == NavSatStatus.STATUS_NO_FIX or not fields[2] or not fields[4]:
            msg.status.status = NavSatStatus.STATUS_NO_FIX
            nan = float('nan')
            msg.latitude = msg.longitude = msg.altitude = nan
            self.fix_pub.publish(msg)
            return

        msg.latitude = to_degrees(fields[2], fields[3])
        msg.longitude = to_degrees(fields[4], fields[5])
        # GGA altitude is above the geoid; NavSatFix wants height above WGS84.
        msg.altitude = float(fields[9]) + float(fields[11] or 0.0)
        self.pending = msg
        self.pending_utc = fields[1]

    def handle_gst(self, fields):
        if self.pending is None or fields[1] != self.pending_utc:
            return
        if fields[6] and fields[7] and fields[8]:
            lat_std, lon_std, alt_std = (float(f) for f in fields[6:9])
            # NavSatFix covariance is ENU: east, north, up.
            self.pending.position_covariance[0] = lon_std ** 2
            self.pending.position_covariance[4] = lat_std ** 2
            self.pending.position_covariance[8] = alt_std ** 2
            self.pending.position_covariance_type = NavSatFix.COVARIANCE_TYPE_DIAGONAL_KNOWN
        self.flush()

    def handle_line(self, line, stamp):
        if not checksum_ok(line):
            return
        sentence = Sentence()
        sentence.header.stamp = stamp
        sentence.header.frame_id = self.frame_id
        sentence.sentence = line
        self.nmea_pub.publish(sentence)

        fields = line.split('*')[0].split(',')
        kind = fields[0][3:]
        try:
            if kind == 'GGA' and len(fields) >= 12:
                self.handle_gga(fields, stamp)
            elif kind == 'GST' and len(fields) >= 9:
                self.handle_gst(fields)
        except ValueError as exc:
            self.get_logger().warning(f'Bad sentence {line!r}: {exc}')

    def spin(self):
        with serial.Serial(self.port, self.baud, timeout=1.0) as device:
            self.get_logger().info(f'Reading {self.port} at {self.baud} baud')
            while rclpy.ok():
                raw = device.readline()
                # Stamp straight after the read, before any parsing delay.
                stamp = self.get_clock().now().to_msg()
                line = raw.decode('ascii', errors='ignore').strip()
                if line:
                    self.handle_line(line, stamp)


def main():
    # Let Ctrl+C raise KeyboardInterrupt; rclpy's own handler would invalidate
    # the context while the read loop is still publishing.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RtkNmeaNode()
    try:
        node.spin()
    except KeyboardInterrupt:
        pass
    except serial.SerialException as exc:
        node.get_logger().error(str(exc))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
