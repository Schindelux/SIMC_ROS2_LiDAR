#!/usr/bin/env python3
import math
import socket
import struct

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class LD06Bridge(Node):
    def __init__(self):
        super().__init__("ld06_bridge")
        d = self.declare_parameter
        self.host = d("host", "192.168.4.1").value
        self.port = d("port", 5000).value
        rate_hz = d("rate_hz", 5.0).value
        self.frame_id = d("frame_id", "laser").value
        self.n_bins = d("n_bins", 360).value
        self.angle_sign = d("angle_sign", -1.0).value        # -1 : horaire -> anti-horaire (REP-103)
        self.angle_offset = d("angle_offset_deg", 0.0).value
        self.range_min = d("range_min", 0.02).value
        self.range_max = d("range_max", 12.0).value
        self.scan_time = d("scan_time", 0.1).value           # ~10 Hz de rotation

        self.pub = self.create_publisher(LaserScan, "scan", 10)
        self.sock = None
        self.last_seq = -1
        self.create_timer(1.0 / rate_hz, self._tick)

    # ---------- réseau ----------
    def _connect(self):
        try:
            s = socket.create_connection((self.host, self.port), timeout=1.0)
            s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.sock = s
            self.last_seq = -1
            self.get_logger().info("Connecté à l'ESP32")
        except OSError as e:
            self.sock = None
            self.get_logger().warn(f"Connexion impossible : {e}", throttle_duration_sec=5.0)

    def _close(self):
        if self.sock:
            self.sock.close()
        self.sock = None

    def _recv_exact(self, n):
        buf = bytearray()
        while len(buf) < n:
            chunk = self.sock.recv(n - len(buf))
            if not chunk:
                raise ConnectionError("connexion fermée")
            buf += chunk
        return bytes(buf)

    def _read_frame(self):
        while True:                                  # resynchronisation sur A5 5A
            if self._recv_exact(1) == b"\xA5" and self._recv_exact(1) == b"\x5A":
                break
        seq, length = struct.unpack("<IH", self._recv_exact(6))
        text = self._recv_exact(length).decode("utf-8", errors="replace") if length else ""
        return seq, text

    # ---------- conversion CSV -> LaserScan ----------
    def _to_scan(self, text):
        n = self.n_bins
        inc = 2.0 * math.pi / n
        ranges = [math.inf] * n
        intens = [0.0] * n
        count = 0
        for line in text.splitlines():
            parts = line.strip().split(",")
            if len(parts) < 4:
                continue
            try:
                a, dist_mm, q = float(parts[1]), float(parts[2]), float(parts[3])
            except ValueError:
                continue                             # ligne d'en-tête
            r = dist_mm / 1000.0
            if not (self.range_min <= r <= self.range_max):
                continue
            ang = (self.angle_sign * a + self.angle_offset) % 360.0
            i = int(round(ang / 360.0 * n)) % n
            if r < ranges[i]:                        # on garde le point le plus proche du bin
                ranges[i] = r
                intens[i] = q
            count += 1
        if count == 0:
            return None

        msg = LaserScan()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.angle_min = 0.0
        msg.angle_max = 2.0 * math.pi - inc
        msg.angle_increment = inc
        msg.scan_time = self.scan_time
        msg.time_increment = self.scan_time / n
        msg.range_min = self.range_min
        msg.range_max = self.range_max
        msg.ranges = ranges
        msg.intensities = intens
        return msg

    # ---------- boucle ----------
    def _tick(self):
        if self.sock is None:
            self._connect()
            if self.sock is None:
                return
        try:
            self.sock.sendall(b"G")
            seq, text = self._read_frame()
        except (OSError, ConnectionError) as e:
            self.get_logger().warn(f"Liaison perdue : {e}")
            self._close()
            return
        if not text or seq == self.last_seq:
            return
        self.last_seq = seq
        msg = self._to_scan(text)
        if msg:
            self.pub.publish(msg)


def main():
    rclpy.init()
    node = LD06Bridge()
    try:
        rclpy.spin(node)
    finally:
        node._close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()