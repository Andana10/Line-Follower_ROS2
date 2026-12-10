#!/usr/bin/env python3
"""
Node Hardware-Abstraction Array 8 Sensor IR Reflektansi (QTR-8 UTCV).

Menyampel pantulan permukaan lantai pada ke-8 koordinat fisik modul QTR-8:
  y_mm = [+32.71, +23.25, +13.79, +4.33, -5.13, -14.59, -24.05, -33.51]
dengan profil kerucut iluminasi LED IR (~7 mm Gaussian footprint), lalu menerbitkan:

  /ir_sensors/analog   (std_msgs/Float32MultiArray) : 8 nilai [0.0 .. 1000.0]
                       0.0   = lantai putih (pantulan IR tinggi)
                       1000.0 = garis hitam (pantulan IR rendah / terserap)
  /ir_sensors/digital  (std_msgs/Int32MultiArray)   : 8 bit [0 atau 1]
                       1 = garis hitam terdeteksi, 0 = lantai putih
"""
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_msgs.msg import Float32MultiArray, Int32MultiArray

# Posisi lateral 8 sensor QTR-8 pada CAD UTCV (mm, +Y = kiri, -Y = kanan)
SENSOR_Y_MM = np.array([32.71, 23.25, 13.79, 4.33, -5.13, -14.59, -24.05, -33.51])
STRIP_SPAN_MM = 75.1  # lebar bentang tanah strip transduser (mm)


class IrSensorArrayNode(Node):

    def __init__(self):
        super().__init__('ir_sensor_array')

        self.declare_parameters('', [
            ('white_brightness', 125.0),   # batas bawah kecerahan lantai putih/abu
            ('black_brightness', 25.0),    # batas atas kecerahan garis hitam
            ('digital_threshold', 500.0),  # ambang komparator digital (0..1000)
            ('beam_sigma_mm', 2.8),        # sebaran berkas LED IR (~6-7 mm spot)
        ])

        self._weights_cache = {}
        self.analog_pub = self.create_publisher(
            Float32MultiArray, 'ir_sensors/analog', 10)
        self.digital_pub = self.create_publisher(
            Int32MultiArray, 'ir_sensors/digital', 10)

        self.create_subscription(
            Image, 'ir/raw_strip', self._strip_cb, qos_profile_sensor_data)

        self.get_logger().info('Array 8 sensor IR (QTR-8) aktif: IR0 (kiri) .. IR7 (kanan)')

    def _get_kernels(self, width: int):
        sigma_mm = float(self.get_parameter('beam_sigma_mm').value)
        key = (width, round(sigma_mm, 3))
        if key not in self._weights_cache:
            # Koordinat Y setiap kolom piksel (kolom 0 = +Y kiri, kolom W-1 = -Y kanan)
            cols_y = (0.5 - np.linspace(0.0, 1.0, width)) * STRIP_SPAN_MM
            # Matriks bobot Gaussian (8 x W) untuk masing-masing fototransistor IR
            diff = SENSOR_Y_MM[:, None] - cols_y[None, :]
            k = np.exp(-0.5 * (diff / max(0.5, sigma_mm)) ** 2)
            k /= k.sum(axis=1, keepdims=True)
            self._weights_cache[key] = k
        return self._weights_cache[key]

    def _strip_cb(self, msg: Image):
        w, h = msg.width, msg.height
        if w == 0 or h == 0:
            return
        img = np.frombuffer(msg.data, dtype=np.uint8).reshape((h, w, -1))
        # Rata-rata kecerahan vertikal & kanal RGB -> profil 1D sepanjang bar sensor (lebar W)
        col_brightness = img.mean(axis=(0, 2))

        kernels = self._get_kernels(w)
        sensor_brightness = kernels @ col_brightness  # (8,)

        w_lvl = float(self.get_parameter('white_brightness').value)
        b_lvl = float(self.get_parameter('black_brightness').value)
        span = max(1.0, w_lvl - b_lvl)

        vals = np.clip((w_lvl - sensor_brightness) / span * 1000.0, 0.0, 1000.0)
        thresh = float(self.get_parameter('digital_threshold').value)

        a_msg = Float32MultiArray()
        a_msg.data = vals.astype(np.float32).tolist()
        self.analog_pub.publish(a_msg)

        d_msg = Int32MultiArray()
        d_msg.data = [1 if v >= thresh else 0 for v in vals]
        self.digital_pub.publish(d_msg)


def main(args=None):
    rclpy.init(args=args)
    node = IrSensorArrayNode()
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
