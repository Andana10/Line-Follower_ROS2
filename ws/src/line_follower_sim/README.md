# Simulasi Robot Line Follower UTCV — Array 8 Sensor IR (QTR-8)

Robot line follower menggunakan model CAD **UTCV** dengan **8 sensor IR reflektansi (QTR-8)** pada lengan depan (tanpa kamera) yang mengikuti garis hitam di atas lantai putih menggunakan *weighted average* + kontrol PID.

## Struktur

```
line_follower_sim/
├── urdf/line_follower.urdf.xacro        # model robot UTCV + 8 frame sensor IR (ir_0..ir_7)
├── meshes/{base.stl, wheel.stl}         # mesh chassis & roda hasil pemisahan CAD UTCV
├── models/line_track/                   # arena 10x10 m + texture jalur (track.png)
├── worlds/line_track.sdf                # world Gazebo
├── line_follower_sim/ir_sensor_node.py  # driver QTR-8: menerbitkan /ir_sensors/analog & /digital
├── line_follower_sim/line_follower_node.py # kontroler: weighted-average IR + PID + monitor IR
├── config/bridge.yaml                   # bridge topic ROS 2 <-> Gazebo
├── config/controller.yaml               # parameter kalibrasi IR, PID & kecepatan
├── launch/sim.launch.py
└── rviz/line_follower.rviz
```

## Topic

| Topic | Tipe | Keterangan |
|---|---|---|
| `/ir_sensors/analog` | `std_msgs/Float32MultiArray` | 8 pembacaan analog IR `[0.0 .. 1000.0]` (`0` = putih, `1000` = garis hitam) |
| `/ir_sensors/digital` | `std_msgs/Int32MultiArray` | 8 status biner komparator IR `[0/1]` (`IR0` kiri s/d `IR7` kanan) |
| `/cmd_vel` | `geometry_msgs/Twist` | perintah kecepatan linier & sudut |
| `/odom` | `nav_msgs/Odometry` | odometri robot |
| `/line_follower/error` | `std_msgs/Float32` | error posisi garis ter-normalisasi (`-1.0` kiri .. `+1.0` kanan) |
| `/line_follower/debug_image` | `sensor_msgs/Image` | panel monitor visual bar 8 sensor IR QTR-8 |

## Memantau Sensor IR & Tuning PID

```bash
ros2 topic echo /ir_sensors/digital
ros2 topic echo /ir_sensors/analog
ros2 param set /line_follower kp 3.5
ros2 param set /line_follower kd 0.45
ros2 param set /line_follower base_speed 0.35
```
