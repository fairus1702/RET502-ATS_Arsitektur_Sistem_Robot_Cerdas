<div align="center">

# ASRC — Simulasi Arsitektur Sistem Robot Cerdas (RET502 / ATS)

**Navigasi Otonom · Persepsi Kamera HSV · IMU + Odometri Lokal · Differential Drive**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58220)
![RViz2](https://img.shields.io/badge/RViz-2-536A94)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-HSV%20Vision-5C3EE8?logo=opencv&logoColor=white)

**Asesmen Tengah Semester (ATS) | Mata Kuliah Arsitektur Sistem Robot Cerdas**

</div>

---

## Daftar Isi

1. [Deskripsi Proyek dan Batasan ATS](#1-deskripsi-proyek-dan-batasan-ats)
2. [Video Simulasi dan Dokumentasi Visual](#2-video-simulasi-dan-dokumentasi-visual)
3. [Arsitektur Sistem (Low-Level, Middleware, dan High-Level)](#3-arsitektur-sistem-low-level-middleware-dan-high-level)
4. [Antarmuka Komunikasi ROS 2](#4-antarmuka-komunikasi-ros-2)
5. [Segmentasi Warna (HSV) dan Klasifikasi Objek](#5-segmentasi-warna-hsv-dan-klasifikasi-objek)
6. [Alur Misi, Kontrol Gerak, dan Pengaman Perangkat Lunak](#6-alur-misi-kontrol-gerak-dan-pengaman-perangkat-lunak)
7. [Hasil Percobaan Setelah Clone dan Dokumentasi Capture](#7-hasil-percobaan-setelah-clone-dan-dokumentasi-capture)
8. [Struktur Repository](#8-struktur-repository)
9. [Cara Clone, Build, dan Menjalankan Simulasi](#9-cara-clone-build-dan-menjalankan-simulasi)
10. [Referensi dan Atribusi](#10-referensi-dan-atribusi)

---

## 1. Deskripsi Proyek dan Batasan ATS

Repository ini mendokumentasikan implementasi **simulasi arsitektur robot bergerak otonom** (*differential drive* — `asrc_robot`) menggunakan **ROS 2 Jazzy**, **Gazebo Harmonic**, dan **RViz2** pada arena berukuran **3 × 3 meter** (Lintasan A dan Lintasan B).

> **Batasan Tahap ATS:**
> Pada tahap Asesmen Tengah Semester (ATS) ini, seluruh pengujian masih dijalankan **sepenuhnya di dalam simulator** (Gazebo Harmonic dan RViz2) dan **belum diimplementasikan pada perangkat keras robot fisik**. Namun, arsitektur workspace sudah memisahkan paket `simulation` (lingkungan simulasi) dan paket `strategy` (kerangka terpisah untuk pengembangan robot asli).

### Ringkasan Tugas Misi
1. Robot bergerak dari area *start* dan melintasi **10 gerbang bola merah–hijau** secara berurutan hanya menggunakan umpan balik kamera dan IMU.
2. Setelah gerbang ke-10 terlewati, robot memotret **kotak biru** terlebih dahulu lalu berpindah memotret **kotak hijau** (tersimpan otomatis sebagai file JPG di `src/simulation/captures/`).
3. Robot melewati celah di antara kotak biru dan kotak hijau menuju zona akhir.
4. Robot melakukan **docking** sejajar di depan formasi **3 bola biru** pada titik *finish*, lalu berhenti penuh (`COMPLETED`).

### Ringkasan Spesifikasi Robot dan Arena
- **Model Penggerak:** Differential drive (`gz::sim::systems::DiffDrive`), jari-jari roda `0.034 m`, jarak antar roda `0.15189 m`.
- **Arena Simulasi:** 3 × 3 m (`lintasan_a.sdf` dan `lintasan_b.sdf`), lebar nominal gerbang `0.34 m`.
- **Sensor Virtual:** Kamera depan `1280 × 720` px (`15 Hz`, FOV horizontal `1.4338 rad`), IMU (`100 Hz`), dan odometri roda (`30 Hz`).
- **Kecepatan Referensi:** Kecepatan dasar autonomous `0.10 m/s` (batas aman node `controller`: linear `±0.30 m/s`, angular `±1.50 rad/s`).

---

## 2. Video Simulasi dan Dokumentasi Visual

### Tautan Video Simulasi
- **Google Drive:** [Folder Video Rekaman Simulasi ASRC](https://drive.google.com/drive/folders/1fJKLmsQa74w7ABtSRfAysmyeChL9g5rd?usp=sharing)

> **Catatan Klarifikasi Durasi Rekaman (~7 menit vs ±3,5–4 menit):**
> Kecepatan gerak robot berjalan normal sesuai konfigurasi proyek (`0.10 m/s`, dengan perlambatan presisi `0.025–0.055 m/s` pada gerbang tikungan, pemotretan kotak, dan docking). Dalam waktu simulasi (*sim time*), satu lintasan selesai sekitar **3,5–4 menit**.
> Pada video rekaman di laptop ini, durasi waktu nyata terlihat sekitar **7 menit** karena **Real-Time Factor (RTF) Gazebo turun ke ~50–54%** akibat komputer menjalankan **Gazebo GUI, RViz2, jendela kamera OpenCV, dan perekaman layar** secara bersamaan (1 detik waktu simulasi membutuhkan ~2 detik waktu nyata). Pada perangkat lain dengan beban grafis lebih ringan, basis kode yang sama dapat berjalan lebih mendekati 100% real-time.

### Cuplikan Tampilan Simulasi

| Navigasi Gerbang (Gazebo + RViz2 + OpenCV) | Tahap Docking dan Notifikasi Foto |
| :---: | :---: |
| ![Navigasi Gerbang](docs/images/simulasi-navigasi.jpg) | ![Tahap Docking](docs/images/simulasi-docking.jpg) |

| Deteksi Awal Objek Kamera OpenCV |
| :---: |
| <img src="docs/images/deteksi-awal-kamera.jpg" alt="Deteksi Bola Merah dan Hijau" width="75%"> |

---

## 3. Arsitektur Sistem (Low-Level, Middleware, dan High-Level)

Sistem simulasi dibangun dengan pemisahan tiga lapisan utama dari **Low-Level** hingga **High-Level** sehingga alur sensor menuju aktuator membentuk lingkar umpan balik tertutup (*closed-loop*), sekaligus memudahkan transisi ke robot fisik di tahap selanjutnya.

```mermaid
flowchart TB
    subgraph HL["High-Level Layer - Persepsi dan Pengambilan Keputusan"]
        VIS["Node vision - Segmentasi HSV dan Capture JPG"]
        SIM["Node simulation - State Machine, Image Servo, dan Gap Assist"]
    end

    subgraph MW["Middleware Layer - Komunikasi ROS 2, Bridge, dan Visualisasi"]
        BR["ros_gz_bridge - Jembatan Topic Gazebo dan ROS 2"]
        RSP["robot_state_publisher dan TF2"]
        VIZ["Node visualize - Jejak RViz2, Marker Arena, dan Preview OpenCV"]
    end

    subgraph LL["Low-Level Layer - Simulator Fisika dan Pengaman Aktuator"]
        CTRL["Node controller - Limiter 0.3 m/s dan Watchdog 0.5 s"]
        GZ["Gazebo Harmonic - Arena SDF, URDF asrc_robot, Sensor Virtual, dan DiffDrive"]
    end

    GZ -->|"Sensor mentah Kamera, IMU, dan Odometri"| BR
    BR -->|"/camera/image_raw dan camera_info"| VIS
    BR -->|"/imu/data dan /odom"| SIM
    BR -->|"/ground_truth/odom dan /tf"| VIZ
    RSP -->|"Transformasi model robot"| VIZ

    VIS -->|"/camera/detections dan /camera/captures"| SIM
    VIS -->|"/camera/preview/image"| VIZ
    SIM -->|"/autonomous/status dan izin capture"| VIS

    SIM -->|"/autonomous/cmd_vel"| CTRL
    CTRL -->|"/robot/cmd_vel terbatasi"| BR
    BR -->|"Perintah kecepatan roda"| GZ
```

### Penjelasan Tiga Lapisan Arsitektur

1. **Low-Level Layer (Simulator Perangkat Keras dan Pengaman Aktuator)**
   - **Gazebo Harmonic (`worlds/` & `urdf/asrc_robot.urdf`):** Menggantikan perangkat keras fisik pada tahap ATS dengan menyimulasikan dinamika roda *differential drive*, kontak lantai, rintangan arena, kamera RGB, IMU, dan odometri.
   - **Node `controller` ([scripts/controller](src/simulation/scripts/controller)):** Berfungsi sebagai pengaman tingkat bawah sebelum perintah dikirim ke aktuator simulasi. Node ini membatasi kecepatan maksimal (`linear_limit = 0.30 m/s`, `angular_limit = 1.50 rad/s`), menolak nilai non-finit (`NaN`/`Inf`), serta menerapkan *watchdog timeout* `0.5` detik (robot berhenti jika tidak ada perintah baru).

2. **Middleware Layer (ROS 2 Jazzy, Bridge, TF, dan Visualisasi)**
   - **`ros_gz_bridge` ([config/bridge.yaml](src/simulation/config/bridge.yaml)):** Mengonversi tipe pesan internal Gazebo (`gz.msgs`) ke topic standar ROS 2 (`sensor_msgs`, `nav_msgs`, `geometry_msgs`, `tf2_msgs`, dan `/clock`).
   - **`robot_state_publisher` & TF2:** Menyebarkan pohon koordinat antar-komponen robot sesuai URDF.
   - **Node `visualize` ([scripts/visualize](src/simulation/scripts/visualize)) & Plugin RViz2 ([capture_notification.cpp](src/simulation/src/capture_notification.cpp)):** Menampilkan jejak perjalanan robot, marker bola/kotak di RViz2, notifikasi saat foto kotak tersimpan, serta jendela preview OpenCV.

3. **High-Level Layer (Persepsi Visual dan Kontrol Misi Otonom)**
   - **Node `vision` ([scripts/vision](src/simulation/scripts/vision)):** Mengolah citra kamera secara *real-time* menggunakan OpenCV (HSV + kontur), mengirim daftar objek terdeteksi, dan menyimpan foto JPG kotak biru serta kotak hijau sesuai otorisasi misi.
   - **Node `simulation` ([scripts/simulation](src/simulation/scripts/simulation)):** Menjalankan otak navigasi otonom berbasis *state machine*, menghubungkan fitur visual kamera dengan orientasi IMU dan bantuan odometri lokal (`gap_waypoint_assist`) untuk melewati gerbang, mengambil foto, melewati celah, hingga *docking*.

---

## 4. Antarmuka Komunikasi ROS 2

Seluruh pertukaran data antarnode dilakukan melalui topic ROS 2. Daftar antarmuka berikut mengacu pada sistem komunikasi ROS 2 yang sama seperti pada referensi [ASRC-Project-1#4-ros-2-communication-interfaces](https://github.com/melanicandra/ASRC-Project-1#4-ros-2-communication-interfaces):

| Topic | Tipe Pesan | Arah Aliran | Kegunaan |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo Bridge → `vision` | Frame citra kamera mentah (`1280×720`, `15 Hz`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo Bridge → `vision` | Parameter kalibrasi intrinsik kamera (`fx, fy, cx, cy`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo Bridge → `simulation` | Data orientasi (*yaw/roll/pitch*) dan laju putar *gyro* |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo Bridge → `simulation` | Odometri roda untuk manuver lokal pindah foto dan celah |
| `/camera/detections` | `std_msgs/msg/String` | `vision` → `simulation` | Daftar objek terdeteksi dalam format JSON |
| `/camera/captures` | `std_msgs/msg/String` | `vision` → `simulation` & RViz | Event saat foto kotak biru/hijau mulai dan selesai disimpan |
| `/camera/capture_status` | `std_msgs/msg/String` | `vision` → Monitor | Status proses pemotretan (`WAITING_GATE`, `CAPTURING`, `DONE`) |
| `/autonomous/status` | `std_msgs/msg/String` | `simulation` → `vision` & Monitor | Status misi, fase aktif, jumlah gerbang, dan izin capture |
| `/autonomous/cmd_vel` | `geometry_msgs/msg/Twist` | `simulation` → `controller` | Perintah kecepatan linear dan angular dari strategi |
| `/robot/cmd_vel` | `geometry_msgs/msg/Twist` | `controller` → Gazebo Bridge | Perintah kecepatan terbatasi menuju plugin *diff-drive* |
| `/camera/preview/image` | `sensor_msgs/msg/Image` | `vision` → `visualize` / RViz2 | Preview kamera `640×360` lengkap dengan anotasi |
| `/camera/detections/image` | `sensor_msgs/msg/Image` | `vision` → Monitor (opsional) | Citra deteksi resolusi penuh (dipublikasikan jika ada subscriber) |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Gazebo Bridge → `visualize` | Posisi robot untuk penggambaran jejak di RViz2 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo Bridge → Semua Node | Sinkronisasi waktu simulasi (`use_sim_time`) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo Bridge → `robot_state_publisher` | Status sudut dan kecepatan joint roda |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo Bridge & RSP → RViz2 | Transformasi koordinat antar-frame |
| `/rviz/robot_trail` | `nav_msgs/msg/Path` | `visualize` → RViz2 | Lintasan jejak robot pada RViz2 |
| `/rviz/arena` | `visualization_msgs/msg/MarkerArray` | `visualize` → RViz2 | Visualisasi 3D arena, bola, dan kotak |

**Catatan Implementasi Topic:**
- Pada source code, node `controller` berlangganan `/cmd_vel`, kemudian [`simulation.launch.py`](src/simulation/launch/simulation.launch.py) melakukan *remapping* `/cmd_vel` ke `/autonomous/cmd_vel`.
- Topic status (`/autonomous/status`, `/camera/captures`, `/camera/capture_status`) menggunakan QoS **`TRANSIENT_LOCAL`** sehingga node atau panel RViz2 yang baru terhubung tetap memperoleh informasi status terakhir.

---

## 5. Segmentasi Warna (HSV) dan Klasifikasi Objek

Persepsi visual di [`src/simulation/scripts/vision`](src/simulation/scripts/vision) memproses piksel kamera secara langsung tanpa membaca koordinat objek dari Gazebo:

1. **Konversi Ruang Warna:** Frame `BGR` diubah ke `HSV` (*Hue, Saturation, Value*) dengan skala OpenCV (`H: 0–179`, `S: 0–255`, `V: 0–255`) agar lebih tahan terhadap perbedaan intensitas cahaya.
2. **Thresholding Tiga Warna (`cv2.inRange`):**
   | Warna Target | Rentang Hue (`H`) | Saturation (`S`) | Value (`V`) | Keterangan |
   |---|---|---|---|---|
   | **Merah** | `0–12` atau `168–179` | `100–255` | `65–255` | Dua rentang digabung karena Hue merah melingkar di ujung `0` dan `179` |
   | **Hijau** | `35–90` | `90–255` | `45–255` | Bola gerbang hijau dan kotak hijau |
   | **Biru** | `95–135` | `100–255` | `45–255` | Kotak biru dan bola docking biru |
3. **Pembersihan Noise dan Ekstraksi Kontur:** Mask difilter dengan `cv2.MORPH_OPEN` (kernel `3×3`), lalu diekstrak konturnya (`cv2.findContours`). Kontur dengan luas `< 18 px²` atau sisi `< 5 px` diabaikan.
4. **Pembedaan Bentuk Bola dan Kotak:**
   Karena bola hijau dan kotak hijau memiliki warna sama, klasifikasi memanfaatkan bentuk kontur dari `cv2.approxPolyDP`, *circularity* ($4\pi A / P^2$), *solidity* ($A / A_{\text{hull}}$), *fill ratio* ($A / (w \cdot h)$), dan rasio `w/h`:
   - **Bola (`red_ball`, `green_ball`, `blue_ball`):** sudut `>= 7`, `circularity >= 0.70`, `solidity >= 0.85`, rasio `0.65–1.45`.
   - **Kotak (`blue_box`, `green_box`):** sudut `4–6`, `solidity >= 0.92`, `fill >= 0.72` (dengan pengecekan tambahan rasio aspek persegi/persegi panjang).
5. **Pemotretan Berurutan:** Foto JPG baru disimpan jika misi sudah melewati 10/10 gerbang, mendapat izin dari `/autonomous/status`, dan kotak terdeteksi stabil selama **3 frame berturut-turut** (urutan wajib: **kotak biru** dulu, baru **kotak hijau**).

---

## 6. Alur Misi, Kontrol Gerak, dan Pengaman Perangkat Lunak

### Alur State Machine Misi
Node `simulation` memisahkan status misi utama (`WAITING`, `RUNNING`, `COMPLETED`, `FAULT`) dari fase manuver berikut:

```mermaid
stateDiagram-v2
    [*] --> WAITING : Tunggu IMU dan Kamera valid
    WAITING --> GATES : Sensor siap
    GATES --> CLEAR_VIEW : Gerbang lewat atau sudut belok tajam
    CLEAR_VIEW --> GATES : Maju pendek bersihkan pandangan
    GATES --> BLUE_CAPTURE : 10 gerbang terkonfirmasi
    BLUE_CAPTURE --> PHOTO_TRANSFER : Foto box_biru tersimpan
    PHOTO_TRANSFER --> GREEN_CAPTURE : Pindah lokal dengan odom dan IMU
    GREEN_CAPTURE --> GAP_ASSIST : Foto box_hijau tersimpan
    GAP_ASSIST --> DOCK : Melewati celah box dengan odom dan IMU
    DOCK --> COMPLETED : Sejajar di depan 3 bola biru
    COMPLETED --> [*]
    GATES --> FAULT : Timeout atau sensor terputus
    GAP_ASSIST --> FAULT : Odometri terputus atau stall
    DOCK --> FAULT : Target hilang melebihi 35 detik
```

### Kontrol Visual dan Pengaman
- **Kontrol Visual (`servo()`):** Kecepatan sudut dihitung proporsional terhadap error posisi horizontal objek di kamera, dikoreksi terhadap normal gerbang dan diredam oleh *yaw rate* IMU ($\omega = \mathrm{clip}(2.4e - 0.60n - 0.10g, -0.65, 0.65)$). Kecepatan maju dikalikan $\cos^3(e)$ agar robot melambat dan meluruskan arah sebelum melaju.
- **Pengaman Perangkat Lunak:**
  - Batas kecepatan `controller`: linear `±0.30 m/s`, angular `±1.50 rad/s`, dan otomatis berhenti bila tanpa perintah baru selama `0.5 s`.
  - Jeda otomatis jika IMU macet `> 0.3 s` (atau `FAULT` jika `> 1.0 s`) dan jika kamera macet `> 0.6 s` (atau `FAULT` jika `> 3.0 s`).
  - Deteksi macet putar (*turn-stall* `> 3 s`), batas pencarian target (`35 s`), serta batas waktu total misi (`600 s`).

---

## 7. Hasil Percobaan Setelah Clone dan Dokumentasi Capture

Setelah workspace di-build dan dijalankan ulang pada laptop uji (menggunakan basis paket yang sama dengan rekan pada [melanicandra/ASRC-Project-1](https://github.com/melanicandra/ASRC-Project-1)), berikut rangkaian kejadian dan hasil yang teramati pada uji **Lintasan B (15 Desember 2026)**:

### Apa yang Terjadi Saat Simulasi Dijalankan
1. **Startup dan Kalibrasi Awal:** Begitu `ros2 launch simulation b.launch.py` dijalankan, tiga jendela terbuka (**Gazebo Sim**, **RViz2**, dan **Kamera Robot B - OpenCV**). Robot menunggu data kamera dan IMU stabil (`WAITING`), lalu mulai mendeteksi bola merah dan hijau dan masuk fase `RUNNING: GATES`.
2. **Pelintasan 10 Gerbang:** Robot bergerak menyusuri arena 3×3 m pada kecepatan dasar `0.10 m/s`. Setiap pasangan bola merah–hijau dipilih berurutan (`#1` sampai `#10`), robot melambat untuk menyelaraskan *heading* pada gerbang tikungan, dan log terminal mencatat kemajuan hingga `Gerbang image servo dilewati: 10/10`. Pada RViz2, garis jejak kuning terbentuk mulus mengikuti lintasan.
3. **Pengambilan Foto Kotak Biru dan Hijau:** Setelah gerbang ke-10, robot masuk fase `CLEAR_VIEW`, menghadap **kotak biru** terlebih dahulu, berhenti sejenak hingga 3 frame stabil, lalu menyimpan file `box_biru_20261215_144804_177439.jpg`. Setelah itu robot berpindah ke posisi depan **kotak hijau** melalui `PHOTO_TRANSFER` (bantuan odometri lokal + IMU) dan menyimpan `box_hijau_20261215_144842_446583.jpg`. RViz2 menampilkan notifikasi foto tersimpan.
4. **Melewati Celah dan Docking Akhir:** Robot menjalankan `GAP_ASSIST` untuk melintasi celah antara kedua kotak, lalu beralih ke `DOCK` dan menyelaraskan kamera tepat ke tengah **3 bola biru** di zona finish hingga berhenti.
5. **Perbandingan Antar Perangkat:** Karena seluruh tampilan grafis dan perekam layar dijalankan bersamaan di laptop ini, RTF Gazebo terbaca `50.20%–53.71%` sehingga waktu rekaman terasa ~7 menit. Namun secara algoritma dan *sim time* (±3,5–4 menit), seluruh urutan misi berjalan normal hingga selesai.

### Bukti Foto Hasil Capture Asli (Uji 15 Desember 2026)

| Foto Ke-1: Kotak Biru (`box_biru`) | Foto Ke-2: Kotak Hijau (`box_hijau`) |
| :---: | :---: |
| <img src="src/simulation/captures/box_biru_20261215_144804_177439.jpg" alt="Capture Kotak Biru" width="100%"> | <img src="src/simulation/captures/box_hijau_20261215_144842_446583.jpg" alt="Capture Kotak Hijau" width="100%"> |
| `box_biru_20261215_144804_177439.jpg` — Diambil pertama saat robot mengunci posisi kotak biru | `box_hijau_20261215_144842_446583.jpg` — Diambil setelah kotak biru; terlihat 3 bola biru docking di latar belakang |

### Ringkasan Hasil Pengujian Teramati
| Parameter Uji | Target | Hasil Pengamatan |
|---|---|---|
| Pelintasan gerbang | 10 gerbang merah–hijau terlewati | Tercapai (`10/10`) tanpa menabrak bola |
| Capture kotak biru | File JPG valid tersimpan | Tersimpan (`box_biru_20261215_144804_177439.jpg`) |
| Capture kotak hijau | File JPG valid tersimpan setelah biru | Tersimpan (`box_hijau_20261215_144842_446583.jpg`) |
| Melewati celah antar kotak | Transisi `GAP_ASSIST` ke `DOCK` aman | Berhasil masuk fase `DOCK` tanpa kontak |
| Docking akhir | Posisi robot menghadap lurus 3 bola biru | Berhasil sejajar di depan 3 bola biru |

---

## 8. Struktur Repository

```text
RET502-ATS_Arsitektur_Sistem_Robot_Cerdas/
├── .gitignore                      # Mengecualikan build/, install/, log/, __pycache__/
├── README.md                       # Dokumentasi proyek
├── docs/
│   └── images/                     # Screenshot simulasi untuk dokumentasi
│       ├── deteksi-awal-kamera.jpg
│       ├── simulasi-docking.jpg
│       └── simulasi-navigasi.jpg
└── src/
    ├── simulation/                 # Paket ROS 2 khusus simulasi Gazebo & RViz2
    │   ├── captures/               # Hasil foto JPG otomatis (box_biru_*.jpg & box_hijau_*.jpg)
    │   ├── config/                 # Parameter autonomous, bridge.yaml, layout.json, navigation.rviz
    │   ├── launch/                 # a.launch.py, b.launch.py, simulation.launch.py
    │   ├── meshes/                 # Model 3D robot (.STL): base, imu, l_wheel, r_wheel
    │   ├── scripts/                # Node Python: controller, vision, simulation, visualize
    │   ├── src/                    # Plugin C++ RViz2 (capture_notification.cpp)
    │   ├── urdf/                   # Deskripsi robot asrc_robot.urdf
    │   └── worlds/                 # Arena Gazebo lintasan_a.sdf dan lintasan_b.sdf
    └── strategy/                   # Paket terpisah untuk persiapan implementasi robot fisik
        ├── config/                 # Konfigurasi parameter autonomous robot asli
        ├── launch/                 # Launch tanpa Gazebo (use_sim_time:=false)
        ├── scripts/                # vision, vision_follow, image_servo.py, gap_assist.py, keyboard, move
        └── tests/                  # Pengujian unit logika tanpa simulator
```

---

## 9. Cara Clone, Build, dan Menjalankan Simulasi

### Prasyarat Sistem
- **OS:** Ubuntu 24.04 LTS
- **ROS 2:** Jazzy Jalisco (`/opt/ros/jazzy`)
- **Simulator & Visualisasi:** Gazebo Harmonic (`ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`), RViz2
- **Python & Vision:** Python 3, OpenCV (`cv_bridge`, `python3-opencv`, `numpy`)

### Langkah 1 — Clone dan Build Workspace
```bash
git clone https://github.com/fairus1702/RET502-ATS_Arsitektur_Sistem_Robot_Cerdas.git asrc
cd asrc
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
*(Setiap membuka terminal baru, jalankan kembali `source /opt/ros/jazzy/setup.bash` dan `source install/setup.bash` di dalam folder `asrc`.)*

### Langkah 2 — Menjalankan Simulasi
```bash
# Menjalankan simulasi Lintasan A
ros2 launch simulation a.launch.py

# Atau menjalankan simulasi Lintasan B
ros2 launch simulation b.launch.py
```
> Hentikan simulasi yang aktif dengan **`Ctrl + C`** sebelum mengganti ke lintasan lain.

### Langkah 3 — Opsi Meringankan Beban Grafis (Opsional)
```bash
# Menonaktifkan jendela OpenCV terpisah (kamera tetap tampil di RViz2)
ros2 launch simulation b.launch.py camera_window:=false

# Menjalankan Gazebo tanpa GUI (headless) untuk menaikkan RTF mendekati 100%
ros2 launch simulation b.launch.py gui:=false

# Menonaktifkan RViz2
ros2 launch simulation a.launch.py rviz:=false
```

### Langkah 4 — Monitoring Topic (Opsional)
```bash
ros2 topic list
ros2 topic echo /autonomous/status
ros2 topic echo /camera/captures
```

### Catatan Paket `strategy` (Tahap Robot Fisik)
Paket `src/strategy` tidak menyalakan Gazebo maupun RViz dan memakai waktu nyata (`use_sim_time:=false`). Ketika diintegrasikan ke robot fisik nantinya, driver kamera, IMU, encoder, dan motor dijalankan terpisah dan dapat dihubungkan melalui remapping topic:
```bash
ros2 launch strategy a.launch.py cmd_vel_topic:=/cmd_vel image_topic:=/webcam/image_raw camera_info_topic:=/webcam/camera_info
```

---

## 10. Referensi dan Atribusi

- **Referensi Proyek Sejawat (Basis Folder Proyek yang Sama pada Perangkat Berbeda):**
  - [melanicandra/ASRC-Project-1](https://github.com/melanicandra/ASRC-Project-1) — referensi penstrukturan antarmuka komunikasi ROS 2 (`#4-ros-2-communication-interfaces`) dan rujukan dokumentasi teknis sistem.
- **Dokumentasi Resmi:**
  - [ROS 2 Jazzy Documentation](https://docs.ros.org/en/jazzy/)
  - [Gazebo Harmonic Documentation](https://gazebosim.org/docs/harmonic/)
  - [OpenCV Documentation](https://docs.opencv.org/4.x/)
- **Atribusi Paket Asal:**
  - Manifest paket [`package.xml`](src/simulation/package.xml) mencantumkan **Wildan** sebagai *maintainer* paket asal dengan lisensi **BSD**.
