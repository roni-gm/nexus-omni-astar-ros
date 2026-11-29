# nexus_bringup

Launch file utama robot Nexus (ROS1) dan peta statis.

## Launch files

| File | Isi |
|---|---|
| `bringup.launch` | `nexus_base` (odom + rosserial) dan URDF/TF robot. Opsional: driver RPLIDAR (`lidar:=true`). |
| `map.launch` | `map_server` saja (`map_name:=bookstore_map`). |
| `localization.launch` | bringup + LiDAR + map_server + AMCL, untuk mengecek lokalisasi. |
| `slam.launch` | gmapping untuk membuat peta. |

### Argumen pemasangan LiDAR

Posisi LiDAR di URDF harus sama dengan pemasangan fisik, kalau tidak scan tidak
akan menempel di dinding peta dan AMCL salah menentukan posisi.

| Argumen | Default | Keterangan |
|---|---|---|
| `lidar_x`, `lidar_y` | `0.0` | offset pusat LiDAR dari pusat robot (m) |
| `lidar_z` | `0.15` | tinggi LiDAR di atas `base_link` (m) |
| `lidar_yaw` | `0.0` | `3.14159` jika depan scan terbalik dengan depan robot |
| `lidar_launch` | `rplidar_a2m8.launch` | file launch sesuai model RPLIDAR |

## Prosedur cek lokalisasi

```bash
roslaunch nexus_bringup localization.launch            # + lidar_yaw:=3.14159 bila perlu
rosrun nexus_navigation scan_map_check.py               # % scan yang menempel di dinding
```

1. RViz, Fixed Frame `map`: set **2D Pose Estimate** sedekat mungkin dengan posisi asli.
2. Gerakkan robot pelan (teleop). `scan_map_check.py` harus stabil > 80 %.
3. Jika rendah:
   - Fixed Frame `odom`, `/scan` Decay Time 10 s, putar robot di tempat 360°.
     Scan "melebar/berputar" → yaw LiDAR atau skala theta odometri salah.
   - Benda di depan robot muncul di belakang → `lidar_yaw:=3.14159`.
   - Maju 1 m (meteran) dan bandingkan dengan `/odom` → cek kalibrasi odometri (Arduino).

## Menjalankan A* standar

```bash
roslaunch nexus_plan_server astar_standar.launch robot:=true    # + lidar_yaw:=... bila perlu
```
atau `robot:=false` (default) jika bringup dan LiDAR sudah jalan terpisah.
