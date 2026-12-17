# Nexus Omni – Perencanaan Jalur A* (ROS Melodic)

Implementasi perencanaan jalur **A\* standar** pada robot **Nexus Omni 4 roda** (omnidirectional), lengkap dengan lokalisasi otomatis, pelacakan jalur *pure pursuit* omni, dan pencatatan data uji. Proyek ini adalah bagian dari Tugas Akhir di Teknik Rekayasa Robotika, Politeknik Negeri Batam.

> **Judul TA:** Implementasi Perencanaan Jalur menggunakan Algoritma A* pada Robot Nexus Omni 4 Roda

<p align="center">
  <img src="docs/robot_3d.png" width="45%"/>
  <img src="docs/peta_uji.png" width="45%"/>
</p>
<p align="center"><i>Kiri: desain 3D robot Nexus Omni. Kanan: peta area uji beserta titik START dan GOAL.</i></p>

---

## Perangkat

| Bagian | Keterangan |
|---|---|
| Komputer utama | Jetson Nano (Ubuntu 18.04, ROS Melodic, mode daya MAXN) |
| Mikrokontroler | Arduino ATmega 2560 + 2× driver motor L298N |
| Penggerak | 4 motor DC dengan encoder, 4 roda omni |
| Sensor | LiDAR RPLIDAR A2M8 |
| Daya | 2 baterai LiPo + 2 step-down converter |
| Visualisasi | RViz di laptop (Ubuntu 22.04, Docker) |

## Cara kerja singkat

1. **Peta**: peta grid dibuat dengan `hector_slam`, dengan resolusi 0,05 m/sel.
2. **Lokalisasi**: AMCL. Posisi awal dicari otomatis dengan mencocokkan scan LiDAR ke peta (`cari_posisi.py`).
3. **Perencanaan jalur A\***:
   - grid 8 tetangga, heuristik *octile*, *open list* min-heap;
   - gerak diagonal tidak boleh memotong sudut rintangan;
   - inflasi rintangan **0,38 m** (radius robot 0,33 m + margin 0,05 m);
   - jika *replan* gagal, jalur lama tetap dipakai dan perencanaan dicoba lagi setiap 0,5 s.
4. **Pelacakan jalur**: *pure pursuit* omni pada 20 Hz, dengan *lookahead* 0,30 m dan kecepatan maksimum 0,35 m/s. Robot bergerak ke segala arah **tanpa memutar badan**.
5. **Keselamatan**: rintangan baru dari LiDAR membuat robot melambat (< 0,38 m) atau berhenti (< 0,35 m).
6. **Pencatatan data**: `run_logger.py` menyimpan hasil setiap uji ke CSV.

## Struktur paket utama

```
src/nexus/
├── nexus_bringup/      # bringup robot + peta (nexus_map)
├── nexus_navigation/   # launch navigasi, lokalisasi, logger, tampilan RViz
│   ├── launch/navigation.launch
│   ├── config/start_pose.yaml
│   └── scripts/  cari_posisi.py, scan_map_check.py, cek_posisi.py, pose_awal.py,
│                 kirim_goal.sh, kembali_start.sh, run_logger.py, tampilan_nav.py
└── nexus_plan_server/  # perencana A* (C++) + path follower omni
tools/                  # sync_jam.sh, tarik_data.sh (dijalankan di laptop)
```

## Cara menjalankan

```bash
# 0. Laptop – sinkron jam (wajib sebelum T1)
./sync_jam.sh

# T1 (Jetson)
roslaunch nexus_bringup bringup.launch
# T2 (Jetson)
roslaunch rplidar_ros rplidar_a2m8.launch
# T3 (Jetson) – uji coba
roslaunch nexus_navigation navigation.launch scenario:=uji max_vel:=0.35
#              data resmi (skenario1 … skenario5)
roslaunch nexus_navigation navigation.launch scenario:=skenario1 max_vel:=0.35
# T4 (laptop)
docker compose up rviz

# T5 (Jetson) – robot diam: lokalisasi
rosrun nexus_navigation cari_posisi.py
rosrun nexus_navigation scan_map_check.py
rosrun nexus_navigation cek_posisi.py

# T6 (Jetson) – kirim goal / kembali ke start
rosrun nexus_navigation kirim_goal.sh
rosrun nexus_navigation kembali_start.sh
```

Parameter penting `navigation.launch`: `scenario`, `follow` (true/false), `max_vel`, `robot_radius` (0,33), `safety_margin` (0,05), `align_start` (false).

## Pengujian

- Satu peta area uji, **5 skenario** dengan jumlah dan posisi rintangan yang berbeda, dan setiap skenario diuji **1 kali**.
- Titik awal dan titik tujuan sama untuk semua skenario:

| | x (m) | y (m) | Keterangan |
|---|---|---|---|
| START | −20,68 | 1,60 | arah hadap 85,3° |
| GOAL | −5,76 | 5,00 | jarak garis lurus 15,29 m |

## Hasil

### Perencanaan jalur A*

| Parameter | Sk. 1 | Sk. 2 | Sk. 3 | Sk. 4 | Sk. 5 |
|---|---|---|---|---|---|
| Rintangan | 0 | – | – | – | – |
| Waktu pencarian (ms) | 67,85 | – | – | – | – |
| Node dieksplorasi | 13.246 | – | – | – | – |
| Panjang jalur (m) | 19,33 | – | – | – | – |
| Jumlah waypoint | 352 | – | – | – | – |
| Jumlah titik belok | 21 | – | – | – | – |
| Jarak minimum ke rintangan (m) | 0,40 | – | – | – | – |
| Tabrakan | 0 | – | – | – | – |

### Pergerakan robot

| Parameter | Sk. 1 | Sk. 2 | Sk. 3 | Sk. 4 | Sk. 5 |
|---|---|---|---|---|---|
| Waktu tempuh (s) | 75,44 | – | – | – | – |
| Jarak tempuh (m) | 19,61 | – | – | – | – |
| Posisi akhir X (m) | −5,712 | – | – | – | – |
| Posisi akhir Y (m) | 5,009 | – | – | – | – |
| Error X (m) | 0,048 | – | – | – | – |
| Error Y (m) | 0,009 | – | – | – | – |
| Kecepatan rata-rata (m/s) | 0,26 | – | – | – | – |

> Skenario 2–5 sedang dalam proses pengambilan data.

<p align="center">
  <img src="docs/rviz_skenario1.jpg" width="60%"/><br>
  <i>Jalur A* skenario 1 pada RViz (garis hijau).</i>
</p>

**Ringkasan skenario 1**:
- Jalur 19,33 m ditemukan dalam 67,85 ms, kira-kira 1,26× jarak garis lurus, karena robot harus memutari ruangan di tengah peta.
- Robot sampai di tujuan dalam 75,44 s, dengan error posisi total 0,049 m.
- Tidak ada tabrakan.

## Data

Setiap uji dicatat otomatis di Jetson pada `~/astar_data/`:

| File | Isi |
|---|---|
| `astar_log.csv` | hasil setiap perencanaan A* |
| `astar_run_log.csv` | satu baris per uji (A* + pergerakan robot) |
| `astar_tabel_laporan.csv` | tabel ringkasan per uji |

Data ditarik ke laptop dengan `tools/tarik_data.sh`, lalu direkap per skenario dengan `rekap_skenario.py`.

## Penulis

**Roni Gunawan Muhammad** – Teknik Rekayasa Robotika, Politeknik Negeri Batam
Pembimbing: Senanjung Prayoga
