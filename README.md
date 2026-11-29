# A* Path Planning — Nexus Omni 4WD (ROS Melodic)

Implementasi **perencanaan jalur dengan algoritma A\*** pada robot omnidirectional **Nexus Omni 4 roda**, dijalankan di robot nyata (Jetson Nano + ROS Melodic, Arduino Mega 2560 sebagai pengendali motor via rosserial) dengan peta hasil SLAM, lokalisasi AMCL, dan pengikut jalur omnidirectional.

> Proyek Tugas Akhir — Program Studi Teknik Rekayasa Robotika, Politeknik Negeri Batam
> Judul: *Implementasi Perencanaan Jalur menggunakan Algoritma A\* pada Robot Nexus Omni 4 Roda*

**English summary:** A ROS1 (Melodic) heuristic A\* global path planner running on a real 4-wheel omnidirectional robot (Jetson Nano + Arduino Mega 2560 motor controller via rosserial), with an omni pure-pursuit follower, LiDAR-based obstacle stopping and replanning, fast AMCL start-pose localization, and automatic per-run experiment logging synced to a laptop.

---

## Fitur

- **A\* dengan heuristik** di atas occupancy grid yang di-*inflate*: `f(n) = g(n) + h(n)`, 8-arah, heuristik *octile* (sesuai gerak diagonal pada grid).
- **Path follower omnidirectional** (pure pursuit `vx, vy`): sisi depan robot (dua roda depan) disejajarkan dengan arah jalur, lalu arah hadap dikunci agar robot tidak berputar selama bergerak.
- **Deteksi rintangan di sepanjang jalur**: titik LiDAR dicek terhadap 0,8 m jalur di depan robot; robot melambat saat rintangan dekat, berhenti sebelum menyentuh, lalu A\* membuat jalur baru (*replan*).
- **Filter dinding**: titik LiDAR yang menempel pada dinding peta tidak dianggap rintangan baru (mengurangi replan palsu akibat error lokalisasi).
- **Lokalisasi cepat**: posisi start disimpan sekali, lalu AMCL dipaksa konvergen tanpa robot bergerak (`/request_nomotion_update`).
- **Pencatatan data otomatis per run** (dari goal diberikan sampai goal tercapai) + ringkasan rata-rata & simpangan baku, disalin otomatis ke laptop.
- **Visualisasi RViz di laptop** (Docker ROS Melodic di Ubuntu 22.04) agar Jetson Nano tidak terbebani.

---

## Perangkat

| Komponen | Keterangan |
|---|---|
| Robot | Nexus Omni 4WD (4 roda omni) |
| Komputer robot | NVIDIA Jetson Nano, Ubuntu 18.04, ROS Melodic |
| Mikrokontroler | Arduino Mega 2560 + 2× driver L298N (rosserial) |
| Sensor | RPLIDAR A2M8 |
| Daya | 2 baterai LiPo + 2 step-down (Jetson; motor/encoder) |
| Laptop | Ubuntu 22.04 + Docker (RViz ROS Melodic) |

---

## Arsitektur sistem

```mermaid
flowchart LR
    subgraph Jetson["Jetson Nano (ROS Master)"]
        A[nexus_bringup<br/>base + rosserial + TF] -->|/odom, TF odom→base| C
        B[rplidar_ros] -->|/scan| C[AMCL]
        M[map_server<br/>peta SLAM] --> C
        M --> P[astar_plan_server<br/>A* heuristik]
        B --> P
        C -->|TF map→odom| P
        P -->|/astar_path| F[astar_path_follower<br/>omni pure pursuit]
        B --> F
        F -->|/cmd_vel| A
        P -. log .-> L[run_logger]
        F -. log .-> L
        L --> D[(~/astar_data/*.csv)]
    end
    U[Arduino Mega 2560<br/>PID + L298N + motor] <-->|rosserial: cmd_vel / encoder| A
    subgraph Laptop["Laptop (Ubuntu 22.04)"]
        R[RViz di Docker] -->|2D Nav Goal| P
        S[tarik_data.sh] -->|rsync| D
    end
```

Alur singkat: **goal (RViz) → A\* membuat jalur di peta → follower mengirim `cmd_vel` → robot bergerak; LiDAR memantau rintangan → berhenti & replan bila perlu → `run_logger` mencatat hasil saat goal tercapai.**

---

## Struktur paket utama

```
src/
├── nexus/
│   ├── nexus_bringup/        # bringup robot, peta, launch lokalisasi
│   ├── nexus_base/           # driver base (Arduino/rosserial), kinematika & PID
│   ├── nexus_description/    # URDF robot
│   ├── nexus_navigation/
│   │   ├── launch/navigation.launch      # map_server + AMCL + A* + follower + logger
│   │   ├── config/amcl_params.yaml       # AMCL model omni-corrected
│   │   ├── config/start_pose.yaml        # posisi start tersimpan
│   │   └── scripts/
│   │       ├── pose_awal.py              # simpan / pasang / rapatkan posisi start
│   │       ├── scan_map_check.py         # cek kecocokan scan LiDAR dengan peta (%)
│   │       ├── ambil_data.sh             # kirim goal tetap N kali (mode robot diam)
│   │       └── run_logger.py             # pencatat data per run
│   └── nexus_plan_server/
│       ├── src/astar_plan_server.cpp     # node A*
│       ├── include/.../astar_plan_server.hpp
│       └── scripts/
│           ├── astar_path_follower.py    # pengikut jalur omnidirectional
│           └── astar_summary.py          # ringkasan per perencanaan
├── hector_slam/              # pemetaan
└── rplidar_ros/              # driver LiDAR
```

> Workspace ini dikembangkan dari workspace bersama tim. Planner lain di `nexus_plan_server` (mis. D\*/PRM) adalah milik rekan satu tim dan tidak termasuk kontribusi proyek ini.

---

## Instalasi (Jetson Nano)

```bash
cd ~/astar
catkin_make
echo "source ~/astar/devel/setup.bash" >> ~/.bashrc
source ~/.bashrc
```

Port perangkat dikunci dengan `/dev/serial/by-id/...` agar Arduino dan LiDAR tidak tertukar saat USB dicabut-pasang.

---

## Menjalankan

Jetson tidak memiliki RTC, jadi jam disinkronkan dari laptop setiap kali dinyalakan (penting untuk TF antar-mesin):

```bash
# di laptop
ssh <user>@<IP_JETSON> "sudo date -s @$(date +%s)"
```

Setiap launch dijalankan di terminal terpisah:

| Terminal | Perintah |
|---|---|
| T1 | `roslaunch nexus_bringup bringup.launch` |
| T2 | `roslaunch rplidar_ros rplidar_a2m8.launch` |
| T3 | `roslaunch nexus_navigation navigation.launch scenario:=skenario1 max_vel:=0.25` |
| T4 (laptop) | RViz (Docker), *Fixed Frame* = `map` |
| T5 (laptop) | `./tarik_data.sh` |

Argumen `navigation.launch`:

| Argumen | Nilai | Fungsi |
|---|---|---|
| `follow` | `true` / `false` | robot bergerak, atau hanya merencanakan jalur (robot diam) |
| `scenario` | `skenario1` … `skenario5` | label skenario di data |
| `max_vel`, `max_wz` | `0.25`, `0.4` | batas kecepatan linear / sudut |
| `robot_radius` | `0.45` | radius robot untuk inflasi & cek rintangan |

### Lokalisasi cepat

```bash
# sekali: setelah 2D Pose Estimate yang akurat
rosrun nexus_navigation pose_awal.py rapat
rosrun nexus_navigation scan_map_check.py   # target > 80 %
rosrun nexus_navigation pose_awal.py simpan

# setiap sesi: robot di titik start yang ditandai
rosrun nexus_navigation pose_awal.py pasang
```

---

## Metodologi pengujian

- Lingkungan **statis**, satu peta, **5 skenario rintangan**, start & goal tetap.
- Setiap skenario diulang **5 kali** dengan A\* heuristik.
- Dua mode pengambilan data:
  - **Robot diam** (`follow:=false`): mengukur kinerja algoritma murni dari posisi start yang identik.
  - **Robot bergerak**: mengukur eksekusi jalur di robot nyata.

### Data yang dicatat (`astar_run_log.csv`, satu baris per run)

| Metrik | Kolom |
|---|---|
| Waktu pencarian (ms) | `waktu_pencarian_ms` |
| Jumlah node dieksplorasi | `node_dieksplorasi` |
| Panjang jalur (m) | `panjang_jalur_m` |
| Jumlah waypoint | `jumlah_waypoint` |
| Jumlah titik belok | `jumlah_titik_belok` |
| Jarak minimum ke rintangan (m) / tabrakan | `jarak_min_rintangan_m`, `tabrakan` |
| Waktu tempuh start → goal (s) | `waktu_tempuh_s` |
| Jarak tempuh aktual & error posisi akhir (m) | `jarak_tempuh_aktual_m`, `error_posisi_akhir_m` |
| Deteksi rintangan & replan (jika ada) | `deteksi_rintangan`, `celah_min_rintangan_m`, `jumlah_replan` |

`astar_run_ringkasan.csv` berisi rata-rata dan simpangan baku per skenario dan mode — diperbarui otomatis setiap run selesai.

---

## Tantangan & solusi selama pengembangan

| Masalah | Solusi |
|---|---|
| Port Arduino & LiDAR tertukar → `Unable to sync` | port dikunci via `/dev/serial/by-id` |
| RViz di Jetson Nano lambat | RViz dipindah ke laptop (Docker ROS Melodic + NVIDIA runtime) |
| Jam Jetson ≠ laptop → error TF *extrapolation* | sinkronisasi jam dari laptop via SSH tanpa password |
| Peta hector_slam rusak saat robot berputar | pemetaan dengan gerak translasi/strafe saja |
| Robot berubah arah hadap saat belok | sejajarkan sisi depan dengan jalur lalu kunci heading (omni) |
| Menabrak rintangan statis (cek jarak terlalu dekat) | cek rintangan di sepanjang jalur + melambat + replan |
| Titik dinding dianggap rintangan baru | filter titik LiDAR di dekat dinding peta |
| Lokalisasi lama & melelahkan | posisi start tersimpan + paksa konvergensi AMCL tanpa bergerak |
| Data hilang / tercecer | logger per run (fsync) + sinkronisasi otomatis ke laptop |

---

## Status

- [x] Pemetaan (hector_slam) & peta ruang uji
- [x] Lokalisasi AMCL + alat posisi start
- [x] Planner A\* dengan heuristik octile
- [x] Path follower omnidirectional + deteksi rintangan & replan
- [x] Pencatatan data otomatis + sinkronisasi ke laptop
- [ ] Kalibrasi gerak lurus (motor/PID)
- [ ] Pengambilan data resmi 5 skenario × 5 run
- [ ] Analisis hasil & penulisan naskah

---

## Penulis

**Roni Gunawan Muhammad** — Teknik Rekayasa Robotika, Politeknik Negeri Batam
