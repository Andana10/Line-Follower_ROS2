#!/usr/bin/env python3
"""
Node Kontroler Line Follower berbasis Array 8 Sensor IR (QTR-8) — Tanpa Kamera.

Alur:
  /ir_sensors/analog  (8 nilai IR 0..1000)
    -> weighted average posisi garis (seperti QTRSensors::readLineBlack())
    -> error ter-normalisasi [-1.0 (kiri) .. +1.0 (kanan)]
    -> PID
    -> /cmd_vel

Topic:
  sub : /ir_sensors/analog           (std_msgs/Float32MultiArray)
  sub : /ir_sensors/digital          (std_msgs/Int32MultiArray)
  pub : /cmd_vel                     (geometry_msgs/Twist)
  pub : /line_follower/error         (std_msgs/Float32)
  pub : /line_follower/debug_image   (sensor_msgs/Image) monitor bar 8 sensor IR
"""
import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image
from std_msgs.msg import Float32, Float32MultiArray, Int32MultiArray

NUM_SENSORS = 8
# Bobot posisi sensor dari IR0 (paling kiri = -1.0) hingga IR7 (paling kanan = +1.0)
SENSOR_WEIGHTS = np.linspace(-1.0, 1.0, NUM_SENSORS, dtype=np.float64)


class LineFollower(Node):

    def __init__(self):
        super().__init__('line_follower')

        self.declare_parameters('', [
            ('base_speed', 0.30),
            ('min_speed', 0.12),
            ('max_angular', 3.5),
            ('search_angular', 1.8),
            ('kp', 3.2),
            ('ki', 0.0),
            ('kd', 0.40),
            ('ir_noise_floor', 80.0),   # abaikan pembacaan analog < 80 dari skala 1000
            ('ir_min_sum', 150.0),      # minimal total sinyal agar garis dianggap terdeteksi
            ('show_window', False),
        ])

        self.bridge = CvBridge()
        self.cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self.err_pub = self.create_publisher(Float32, 'line_follower/error', 10)
        self.dbg_pub = self.create_publisher(Image, 'line_follower/debug_image', 10)

        self.digital = [0] * NUM_SENSORS
        self.analog = np.zeros(NUM_SENSORS, dtype=np.float64)
        self.prev_error = 0.0
        self.d_filtered = 0.0
        self.integral = 0.0
        self.last_time = None
        self.lost_frames = 0
        self.line_found = False
        self.last_twist = Twist()

        self.create_subscription(Int32MultiArray, 'ir_sensors/digital',
                                 self._digital_cb, 10)
        self.create_subscription(Float32MultiArray, 'ir_sensors/analog',
                                 self._analog_cb, 10)
        # Render panel visual monitor IR pada 20 Hz
        self.create_timer(0.05, self._publish_monitor)

        self.get_logger().info('Kontroler IR Line Follower siap. Menunggu data /ir_sensors/analog...')

    def p(self, name):
        return self.get_parameter(name).value

    def _digital_cb(self, msg: Int32MultiArray):
        if len(msg.data) == NUM_SENSORS:
            self.digital = list(msg.data)

    def _analog_cb(self, msg: Float32MultiArray):
        if len(msg.data) != NUM_SENSORS:
            return
        vals = np.array(msg.data, dtype=np.float64)
        self.analog = vals

        noise = float(self.p('ir_noise_floor'))
        clean = np.where(vals >= noise, vals, 0.0)
        total = float(clean.sum())

        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.016 if self.last_time is None else max(1e-3, now - self.last_time)
        self.last_time = now

        twist = Twist()
        if total >= float(self.p('ir_min_sum')):
            self.line_found = True
            self.lost_frames = 0

            # Weighted average (persis metode QTRSensors::readLineBlack)
            error = float(np.dot(SENSOR_WEIGHTS, clean) / total)
            self.integral = float(np.clip(self.integral + error * dt, -1.0, 1.0))
            raw_deriv = (error - self.prev_error) / dt
            self.d_filtered = 0.6 * self.d_filtered + 0.4 * raw_deriv
            self.prev_error = error

            u = (float(self.p('kp')) * error
                 + float(self.p('ki')) * self.integral
                 + float(self.p('kd')) * self.d_filtered)
            max_w = float(self.p('max_angular'))
            twist.angular.z = float(np.clip(-u, -max_w, max_w))

            base = float(self.p('base_speed'))
            vmin = float(self.p('min_speed'))
            twist.linear.x = max(vmin, base * (1.0 - min(1.0, abs(error)) * 0.75))
            self.err_pub.publish(Float32(data=error))
        else:
            self.line_found = False
            self.lost_frames += 1
            direction = -1.0 if self.prev_error > 0 else 1.0
            twist.linear.x = 0.0 if self.lost_frames > 8 else 0.05
            twist.angular.z = direction * float(self.p('search_angular'))
            if self.lost_frames == 1:
                self.get_logger().warn('Semua sensor IR kehilangan garis! Mencari...')

        self.last_twist = twist
        self.cmd_pub.publish(twist)

    def _publish_monitor(self):
        """Buat gambar dashboard status 8 sensor IR untuk rqt_image_view / RViz."""
        w, h = 440, 230
        panel = np.full((h, w, 3), 30, dtype=np.uint8)

        cv2.putText(panel, 'UTCV QTR-8 IR Sensor Array Monitor', (14, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (230, 230, 230), 1, cv2.LINE_AA)

        margin_x = 35
        spacing = (w - 2 * margin_x) // (NUM_SENSORS - 1)
        bar_bottom = 155
        bar_max_h = 85

        for i in range(NUM_SENSORS):
            cx = margin_x + i * spacing
            val = float(self.analog[i])
            dig = self.digital[i] if i < len(self.digital) else (1 if val >= 500 else 0)

            # Bingkai bar analog
            cv2.rectangle(panel, (cx - 14, bar_bottom - bar_max_h),
                          (cx + 14, bar_bottom), (80, 80, 80), 1)
            bh = int(round(np.clip(val / 1000.0, 0.0, 1.0) * bar_max_h))
            color = (0, 220, 80) if dig else (180, 130, 50)
            if bh > 0:
                cv2.rectangle(panel, (cx - 13, bar_bottom - bh),
                              (cx + 13, bar_bottom - 1), color, -1)

            # Indikator LED digital bulat + label IR0..IR7
            led_col = (0, 60, 255) if dig else (70, 70, 70)
            cv2.circle(panel, (cx, 48), 9, led_col, -1, cv2.LINE_AA)
            cv2.circle(panel, (cx, 48), 9, (180, 180, 180), 1, cv2.LINE_AA)
            cv2.putText(panel, f'IR{i}', (cx - 13, 173),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.40, (210, 210, 210), 1, cv2.LINE_AA)
            cv2.putText(panel, f'{int(val)}', (cx - 15, 188),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.35, (160, 200, 160), 1, cv2.LINE_AA)

        # Garis skala posisi centroid (-1..+1)
        track_y = 204
        cv2.line(panel, (margin_x, track_y), (w - margin_x, track_y), (110, 110, 110), 2)
        mid_x = w // 2
        cv2.line(panel, (mid_x, track_y - 6), (mid_x, track_y + 6), (255, 255, 0), 1)

        if self.line_found:
            px = int(round(mid_x + self.prev_error * (w / 2 - margin_x)))
            cv2.circle(panel, (px, track_y), 6, (0, 0, 255), -1, cv2.LINE_AA)
            status = f'err={self.prev_error:+.2f}  v={self.last_twist.linear.x:.2f} m/s  w={self.last_twist.angular.z:+.2f} rad/s'
            scol = (120, 240, 120)
        else:
            status = f'LINE LOST (searching w={self.last_twist.angular.z:+.2f} rad/s)'
            scol = (60, 80, 255)

        cv2.putText(panel, status, (14, 223),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.44, scol, 1, cv2.LINE_AA)

        msg = self.bridge.cv2_to_imgmsg(panel, encoding='bgr8')
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        self.dbg_pub.publish(msg)

        if self.p('show_window'):
            cv2.imshow('UTCV QTR-8 IR Monitor', panel)
            cv2.waitKey(1)

    def stop(self):
        self.cmd_pub.publish(Twist())


def main(args=None):
    rclpy.init(args=args)
    node = LineFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.stop()
        node.destroy_node()
        cv2.destroyAllWindows()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
