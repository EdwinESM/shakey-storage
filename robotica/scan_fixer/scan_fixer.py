#!/usr/bin/env python3
"""
scan_fixer.py  -  MR3002C (MentorPi A1 con LiDAR LD19)

Problema 1: el LD19 entrega un numero variable de puntos por vuelta (501, 502,
503...). slam_toolbox registra el sensor con el primer escaneo y DESCARTA todos
los que traen otro numero de puntos.

Problema 2: el LD19 publica angulos de 0 a 360 grados, pero rf2o_laser_odometry
supone un escaneo centrado en el frente (de -180 a +180 grados) y no usa
angle_min. Con el escaneo de 0 a 360, rf2o confunde el frente con la parte de
atras y reporta el avance como retroceso (vx con signo invertido).

Este nodo re-muestrea cada escaneo a rejillas angulares fijas y publica:
  /scan_fixed  rejilla de 0 a 360 grados    -> para slam_toolbox
  /scan_rf2o   rejilla de -180 a +180 grados -> para rf2o_laser_odometry

Suscribe: /scan_raw (sensor_msgs/LaserScan)
"""
import math
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

TWO_PI = 2.0 * math.pi


def resample(msg, n_out, out_min, out_inc):
    """Para cada angulo de la rejilla fija toma la lectura original mas cercana.
    Si el escaneo original cubre la vuelta completa, los angulos se envuelven."""
    ranges, intens = msg.ranges, msg.intensities
    n_in, inc, a_min = len(ranges), msg.angle_increment, msg.angle_min
    full = abs((msg.angle_max - msg.angle_min) - TWO_PI) < 2.0 * abs(inc)
    out_r = [float('inf')] * n_out
    out_i = [0.0] * n_out
    for k in range(n_out):
        d = out_min + k * out_inc - a_min
        if full:
            d %= TWO_PI
        j = int(round(d / inc))
        if full and j >= n_in:
            j -= n_in
        if 0 <= j < n_in:
            out_r[k] = ranges[j]
            if j < len(intens):
                out_i[k] = intens[j]
    return out_r, out_i


class ScanFixer(Node):
    def __init__(self):
        super().__init__('scan_fixer')
        self.n_out = self.declare_parameter('num_points', 500).value
        self.ref = None  # (angle_min, angle_max) del primer escaneo
        self.pub_slam = self.create_publisher(LaserScan, '/scan_fixed', qos_profile_sensor_data)
        self.pub_rf2o = self.create_publisher(LaserScan, '/scan_rf2o', qos_profile_sensor_data)
        self.create_subscription(LaserScan, '/scan_raw', self.cb, qos_profile_sensor_data)
        self.count = 0
        self.get_logger().info(f'scan_fixer listo: /scan_raw -> /scan_fixed y /scan_rf2o con {self.n_out} puntos')

    def make(self, msg, a_min, a_max):
        inc = (a_max - a_min) / (self.n_out - 1)
        r, i = resample(msg, self.n_out, a_min, inc)
        out = LaserScan()
        out.header = msg.header
        out.angle_min, out.angle_max, out.angle_increment = a_min, a_max, inc
        out.time_increment = msg.time_increment
        out.scan_time = msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.ranges, out.intensities = r, i
        return out

    def cb(self, msg):
        if self.ref is None:
            self.ref = (msg.angle_min, msg.angle_max)
            self.get_logger().info(f'Escaneo original: {math.degrees(self.ref[0]):.1f} a '
                                   f'{math.degrees(self.ref[1]):.1f} grados')
        # slam_toolbox: misma cobertura que el original, numero de puntos fijo
        self.pub_slam.publish(self.make(msg, self.ref[0], self.ref[1]))
        # rf2o: escaneo centrado en el frente, de -180 a +180 grados (sin repetir el extremo)
        n = self.n_out
        self.pub_rf2o.publish(self.make(msg, -math.pi, -math.pi + TWO_PI * (n - 1) / n))
        self.count += 1
        if self.count % 100 == 0:
            self.get_logger().info(f'{self.count} escaneos re-muestreados (ultimo de entrada: {len(msg.ranges)} puntos)')


def main():
    rclpy.init()
    node = ScanFixer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
