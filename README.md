<div align="center">

# ASRC — Simulasi Arsitektur Sistem Robot Cerdas (RET502 / ATS)

### Autonomous Mobile Robot Simulation · ROS 2 Jazzy & Gazebo Harmonic

**Navigasi Otonom · Persepsi Kamera HSV · IMU + Odometri Lokal · Differential Drive**

![ROS 2](https://img.shields.io/badge/ROS%202-Jazzy-22314E?logo=ros&logoColor=white)
![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-F58220)
![RViz2](https://img.shields.io/badge/RViz-2-536A94)
![Python](https://img.shields.io/badge/Python-3-3776AB?logo=python&logoColor=white)
![OpenCV](https://img.shields.io/badge/OpenCV-HSV%20Vision-5C3EE8?logo=opencv&logoColor=white)

**Asesmen Tengah Semester (ATS) | Arsitektur Sistem Robot Cerdas**

[Deskripsi](#-1-deskripsi-proyek--batasan-ats) · [Video & Preview](#-2-video-simulasi--preview-tampilan) · [Arsitektur](#-3-arsitektur-sistem-low-level-middleware-high-level) · [Topic ROS 2](#-4-daftar-topic-ros-2) · [Segmentasi Warna](#-5-segmentasi-warna-hsv--deteksi-objek) · [Struktur Repo](#-7-struktur-repository) · [Cara Menjalankan](#-8-cara-clone-build--menjalankan-simulasi)

</div>

---

## 📋 Daftar Isi

1. [Deskripsi Proyek & Batasan ATS](#-1-deskripsi-proyek--batasan-ats)
2. [Video Simulasi & Preview Tampilan](#-2-video-simulasi--preview-tampilan)
3. [Arsitektur Sistem (Low-Level, Middleware, High-Level)](#-3-arsitektur-sistem-low-level-middleware-high-level)
4. [Daftar Topic ROS 2](#-4-daftar-topic-ros-2)
5. [Segmentasi Warna (HSV) & Deteksi Objek](#-5-segmentasi-warna-hsv--deteksi-objek)
6. [Alur Misi & State Machine Autonomous](#-6-alur-misi--state-machine-autonomous)
7. [Struktur Repository](#-7-struktur-repository)
8. [Cara Clone, Build, & Menjalankan Simulasi](#-8-cara-clone-build--menjalankan-simulasi)
9. [Catatan Paket `strategy` (Persiapan Robot Fisik)](#-9-catatan-paket-strategy-persiapan-robot-fisik)

---

## 🎯 1. Deskripsi Proyek & Batasan ATS

Repository ini berisi implementasi **simulasi robot bergerak otonom** (*differential drive* — `asrc_robot`) menggunakan **ROS 2 Jazzy**, **Gazebo Harmonic**, dan **RViz2** pada arena berukuran **3 × 3 meter** (Lintasan A dan Lintasan B).

> **Catatan Batasan ATS:**
> Proyek pada tahap **ATS** ini masih dijalankan sepenuhnya dalam **lingkungan simulasi** (belum diujicobakan ke perangkat keras / robot fisik). Meski demikian, struktur kode sudah memisahkan paket `simulation` (khusus simulasi Gazebo/RViz) dan paket `strategy` (kerangka terpisah yang disiapkan untuk integrasi driver hardware robot asli pada tahap lanjutan).

### Tujuan Misi Robot
1. Melintasi **10 gerbang bola merah–hijau** secara berurutan dari titik *start* menggunakan kamera depan dan IMU.
2. Setelah gerbang ke-10, robot memotret **kotak biru** terlebih dahulu lalu **kotak hijau** secara berurutan (file JPG tersimpan otomatis di `src/simulation/captures/`).
3. Melewati celah di antara kotak biru dan kotak hijau menuju zona akhir.
4. Melakukan **docking** tepat di depan formasi **3 bola biru** pada titik *finish*.

### Spesifikasi Robot Simulasi (`asrc_robot`)
| Komponen | Spesifikasi |
|---|---|
| Tipe Penggerak | Differential Drive (`gz::sim::systems::DiffDrive`) |
| Jarak Antar Roda (*wheel separation*) | `0.15189 m` |
| Jari-jari Roda (*wheel radius*) | `0.034 m` |
| Kamera Depan | `1280 × 720` px, `15 Hz`, FOV horizontal `1.4338 rad` (~82.15°) |
| Sensor IMU | `100 Hz` (orientasi quaternion & kecepatan sudut `gyro z`) |
| Odometri Roda | `30 Hz` (`/odom`) + ground truth (`/ground_truth/odom`) |
| Kecepatan Utama Autonomous | `0.10 m/s` (batas aman controller: `0.3 m/s` linear, `1.5 rad/s` angular) |

---

## 🎥 2. Video Simulasi & Preview Tampilan

### Video Rekaman Simulasi (Google Drive)
- **Link Video Simulasi:** [Folder Video Simulasi ASRC (Google Drive)](https://drive.google.com/drive/folders/1fJKLmsQa74w7ABtSRfAysmyeChL9g5rd?usp=sharing)

> **Klarifikasi Durasi Video (~7 menit vs ~3,5 menit):**
> Kecepatan gerak robot pada simulasi berjalan normal sesuai standar proyek (**`0.10 m/s`**, dengan perlambatan presisi `0.025–0.055 m/s` saat pendekatan gerbang sudut, pemotretan kotak, dan docking). Secara waktu dunia simulasi (*sim time*), satu kali lintasan selesai dalam **± 3,5–4 menit**.
> Pada video rekaman, durasi waktu nyata terlihat menjadi sekitar **7 menit** karena **Real-Time Factor (RTF) Gazebo turun ke ~50–54%** akibat komputer merender **Gazebo GUI, RViz2, jendela OpenCV, dan perekaman layar** secara bersamaan (1 detik waktu simulasi membutuhkan ~2 detik waktu nyata).

### Cuplikan Tampilan Simulasi

<table>
<tr>
<td width="50%" align="center">
<img src="docs/images/simulasi-navigasi.jpg" alt="Navigasi Gerbang di Gazebo, RViz2, dan OpenCV" width="100%">
<br><b>Navigasi Gerbang (Gazebo Sim + RViz2 + OpenCV)</b>
</td>
<td width="50%" align="center">
<img src="docs/images/simulasi-docking.jpg" alt="Tahap Docking dan Notifikasi Foto di RViz2" width="100%">
<br><b>Foto Kotak Tersimpan & Docking di Depan 3 Bola Biru</b>
</td>
</tr>
<tr>
<td colspan="2" align="center">
<img src="docs/images/deteksi-awal-kamera.jpg" alt="Deteksi Objek Bola Merah dan Hijau pada OpenCV" width="75%">
<br><b>Deteksi Kamera OpenCV: Bounding Box Bola Merah & Bola Hijau</b>
</td>
</tr>
</table>

---

## 🏗️ 3. Arsitektur Sistem (Low-Level, Middleware, High-Level)

Arsitektur perangkat lunak di dalam paket `simulation` dibagi menjadi tiga lapisan utama agar mudah dipahami dan nantinya mudah diganti dari simulasi ke robot fisik:

```mermaid
flowchart LR
    subgraph LL["1. Low-Level Layer (Simulator & Safety Controller)"]
        GZ["Gazebo Harmonic\n(lintasan_a/b.sdf + asrc_robot.urdf)"]
        CTRL["Node: controller\n(Limiter 0.3 m/s & Watchdog 0.5 s)"]
    end

    subgraph MW["2. Middleware Layer (ROS 2 Jazzy & Bridge)"]
        BR["ros_gz_bridge\n(bridge.yaml)"]
        RSP["robot_state_publisher & TF2"]
        VIZ["Node: visualize\n(RViz2 Markers + OpenCV Preview)"]
    end

    subgraph HL["3. High-Level Layer (Persepsi & Navigasi)"]
        VIS["Node: vision\n(Segmentasi HSV + Capture JPG)"]
        SIM["Node: simulation\n(State Machine + Image Servo + Gap Assist)"]
    end

    GZ -->|"/camera/image_raw, /imu/data, /odom"| BR
    BR -->|"ROS 2 Sensor Topics"| VIS
    BR -->|"IMU & Odometry"| SIM
    BR -->|"TF & Ground Truth"| VIZ
    RSP -->|"Robot Model TF"| VIZ
    VIS -->|"/camera/detections & /camera/captures"| SIM
    VIS -->|"/camera/preview/image"| VIZ
    SIM -->|"/autonomous/status"| VIS
    SIM -->|"/autonomous/cmd_vel"| CTRL
    CTRL -->|"/robot/cmd_vel"| BR
    BR -->|"Twist Motor Command"| GZ
```

### Penjelasan Masing-Masing Layer

1. **Low-Level Layer (Simulasi Fisika, Sensor Virtual & Pengaman Aktuator)**
   - **Gazebo Harmonic** mensimulasikan fisika arena (`lintasan_a.sdf` / `lintasan_b.sdf`), model robot (`asrc_robot.urdf` + mesh `.STL`), penggerak *differential drive*, sensor kamera `1280×720`, IMU `100 Hz`, dan odometri roda `30 Hz`.
   - **Node `controller`** ([scripts/controller](src/simulation/scripts/controller)) bertindak sebagai lapisan pengaman terakhir sebelum perintah gerak dikirim ke motor simulasi:
     - Membatasi kecepatan maksimal (`linear_limit = 0.3 m/s`, `angular_limit = 1.5 rad/s`).
     - Menerapkan *command timeout* (`0.5 detik`): jika node high-level berhenti mengirim perintah, robot otomatis berhenti (`Twist(0, 0)`).
   - *(Pada robot fisik nanti, layer Gazebo ini digantikan oleh mikrokontroler/driver motor, encoder roda, IMU fisik, dan kamera USB.)*

2. **Middleware Layer (Komunikasi ROS 2, Bridge & Visualisasi)**
   - **ROS 2 Jazzy** menghubungkan seluruh node secara *publish–subscribe* asinkron.
   - **`ros_gz_bridge`** ([config/bridge.yaml](src/simulation/config/bridge.yaml)) menjembatani topic internal Gazebo (`gz.msgs`) menjadi topic standar ROS 2 (`sensor_msgs`, `nav_msgs`, `geometry_msgs`, `tf2_msgs`, `/clock`).
   - **`robot_state_publisher`** mempublikasikan transformasi link URDF robot (`/tf`).
   - **Node `visualize`** ([scripts/visualize](src/simulation/scripts/visualize)) dan plugin C++ **`capture_notification`** ([src/capture_notification.cpp](src/simulation/src/capture_notification.cpp)) mengirim jejak robot (`/rviz/robot_trail`), marker arena (`/rviz/arena`), notifikasi foto di RViz2, serta jendela preview kamera OpenCV.

3. **High-Level Layer (Persepsi Visual & Pengambilan Keputusan Otonom)**
   - **Node `vision`** ([scripts/vision](src/simulation/scripts/vision)) melakukan pengolahan citra OpenCV (segmentasi warna HSV, deteksi bola & kotak), mempublikasikan hasil deteksi ke `/camera/detections`, serta menyimpan foto JPG kotak biru lalu kotak hijau ketika diizinkan oleh status misi.
   - **Node `simulation`** ([scripts/simulation](src/simulation/scripts/simulation)) menjalankan logika utama navigasi otonom: menggabungkan fitur gambar kamera (*image servoing*), kompensasi heading dari **IMU**, bantuan waypoint lokal berbasis **odometri roda** saat pindah foto / melewati celah (`gap_waypoint_assist`), hingga fase *docking*.

---

## 📡 4. Daftar Topic ROS 2

Berikut ringkasan topic utama yang aktif selama simulasi berjalan:

| Topic | Tipe Pesan | Publisher → Subscriber | Fungsi |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/Image` | Gazebo Bridge → `vision` | Citra mentah kamera depan robot (`1280×720`, `15 Hz`) |
| `/camera/camera_info` | `sensor_msgs/CameraInfo` | Gazebo Bridge → `vision` | Parameter kalibrasi intrinsik kamera (`fx, fy, cx, cy`) |
| `/imu/data` | `sensor_msgs/Imu` | Gazebo Bridge → `simulation` | Orientasi yaw/roll/pitch dan kecepatan sudut *gyro* (`100 Hz`) |
| `/odom` | `nav_msgs/Odometry` | Gazebo Bridge → `simulation` | Odometri roda untuk bantuan lokal pindah foto & celah (`30 Hz`) |
| `/ground_truth/odom` | `nav_msgs/Odometry` | Gazebo Bridge → `visualize` | Posisi robot sebenarnya untuk jejak lintasan di RViz2 |
| `/camera/detections` | `std_msgs/String` (JSON) | `vision` → `simulation` | Daftar objek terdeteksi (`label`, `bbox`, `center`, `area_px`) |
| `/camera/preview/image` | `sensor_msgs/Image` | `vision` → `visualize` / RViz2 | Preview kamera `640×360` lengkap dengan *bounding box* |
| `/camera/detections/image` | `sensor_msgs/Image` | `vision` → (opsional monitor) | Stream beranotasi resolusi penuh (aktif jika ada subscriber) |
| `/camera/captures` | `std_msgs/String` (JSON) | `vision` → `simulation` & RViz | Event saat foto kotak biru / hijau mulai & selesai disimpan |
| `/camera/capture_status` | `std_msgs/String` (JSON) | `vision` → monitor | Status tahapan pemotretan (`WAITING_GATE`, `CAPTURING`, `DONE`) |
| `/autonomous/status` | `std_msgs/String` (JSON) | `simulation` → `vision` & monitor | Status fase misi, jumlah gerbang, mode navigasi, & izin foto |
| `/autonomous/cmd_vel` | `geometry_msgs/Twist` | `simulation` → `controller` | Perintah kecepatan linear (`x`) & angular (`z`) dari logika misi |
| `/robot/cmd_vel` | `geometry_msgs/Twist` | `controller` → Gazebo Bridge | Perintah kecepatan final ke aktuator *diff drive* Gazebo |
| `/rviz/robot_trail` | `nav_msgs/Path` | `visualize` → RViz2 | Garis jejak lintasan yang telah dilalui robot |
| `/rviz/arena` | `visualization_msgs/MarkerArray` | `visualize` → RViz2 | Visualisasi posisi bola, kotak, dan batas arena 3×3 m |

---

## 🎨 5. Segmentasi Warna (HSV) & Deteksi Objek

Proses persepsi visual ditangani oleh fungsi `detect_objects()` di [src/simulation/scripts/vision](src/simulation/scripts/vision) murni dari data piksel kamera (tanpa membaca koordinat objek dari simulator):

1. **Konversi Ruang Warna (`BGR` → `HSV`)**
   Frame dari kamera dikonversi dari `BGR` ke **HSV (*Hue, Saturation, Value*)** agar pendeteksian warna lebih stabil terhadap variasi bayangan dibanding RGB.

2. **Thresholding Warna (`cv2.inRange`)**
   Tiga *mask* warna dibuat dengan rentang nilai OpenCV HSV (`H: 0–179`, `S: 0–255`, `V: 0–255`):
   | Warna | Rentang HSV (`H, S, V`) | Keterangan |
   |---|---|---|
   | **Merah** | `(0, 100, 65)` s/d `(12, 255, 255)` **OR** `(168, 100, 65)` s/d `(179, 255, 255)` | Dua rentang digabung karena Hue merah berada di ujung `0` dan `179` |
   | **Hijau** | `(35, 90, 45)` s/d `(90, 255, 255)` | Untuk bola gerbang hijau dan kotak hijau |
   | **Biru** | `(95, 100, 45)` s/d `(135, 255, 255)` | Untuk kotak biru dan bola docking biru |

3. **Pembersihan Noise & Ekstraksi Kontur**
   - Setiap *mask* dibersihkan dengan operasi morfologi `cv2.MORPH_OPEN` menggunakan kernel `3×3`.
   - Kontur dicari dengan `cv2.findContours`, lalu disaring agar hanya objek dengan luas `area >= 18 px` dan lebar/tinggi bounding box `>= 5 px` yang diproses.

4. **Klasifikasi Bentuk (Bola vs Kotak)**
   Dari setiap kontur dihitung jumlah sudut poligon (`cv2.approxPolyDP`), *circularity*, *solidity*, *fill ratio*, dan rasio aspek `w/h`:
   - **Kotak (`blue_box`, `green_box`)**: memiliki `4–6` sudut (`vertices`), `solidity >= 0.92`, dan `fill >= 0.72` (sesuai proporsi persegi/persegi panjang).
   - **Bola (`red_ball`, `green_ball`, `blue_ball`)**: memiliki `>= 7` sudut, `circularity >= 0.70`, `solidity >= 0.85`, dan rasio `0.65 <= w/h <= 1.45`.

5. **Pemotretan Berurutan (JPG Capture)**
   Setelah gerbang ke-10 selesai (`gates_passed == 10`), node `vision` menunggu izin dari `/autonomous/status` dan memastikan target kotak terlihat stabil selama **3 frame berturut-turut** sebelum menyimpan JPG kualitas 95% ke `src/simulation/captures/` (urutan wajib: **kotak biru dulu**, baru **kotak hijau**).

---

## 🔄 6. Alur Misi & State Machine Autonomous

Di dalam node [scripts/simulation](src/simulation/scripts/simulation), navigasi berjalan menggunakan *state machine* berbasis fase berikut:

```mermaid
stateDiagram-v2
    [*] --> WAITING : Tunggu IMU & Kamera valid
    WAITING --> GATES : Sensor siap
    GATES --> CLEAR_VIEW : Gerbang 1..9 dilewati / sudut tajam
    CLEAR_VIEW --> GATES : Maju pendek bersihkan pandangan
    GATES --> BLUE_CAPTURE : Gerbang 10/10 selesai
    BLUE_CAPTURE --> PHOTO_TRANSFER : Foto box_biru_*.jpg tersimpan
    PHOTO_TRANSFER --> GREEN_CAPTURE : Pindah ke posisi foto hijau (odom + IMU)
    GREEN_CAPTURE --> GAP_ASSIST : Foto box_hijau_*.jpg tersimpan
    GAP_ASSIST --> DOCK : Melewati celah antar kotak (odom + IMU)
    DOCK --> COMPLETED : Sejajar di depan 3 bola biru
    COMPLETED --> [*]
```

- **Proteksi Kegagalan (`FAULT`)**: jika data IMU terputus `> 1 dtk`, kamera terputus `> 3 dtk`, target tidak ditemukan `> 35 dtk`, atau robot gagal berputar sesuai perintah (indikasi menabrak rintangan), robot langsung masuk mode `FAULT` dan berhenti.

---

## 📁 7. Struktur Repository

```text
asrc/
├── docs/
│   └── images/                     # Screenshot preview simulasi untuk dokumentasi
├── README.md                       # Dokumentasi utama proyek
└── src/
    ├── simulation/                 # Paket ROS 2 utama untuk simulasi Gazebo & RViz2
    │   ├── captures/               # Hasil foto JPG otomatis (box_biru_*.jpg & box_hijau_*.jpg)
    │   ├── config/                 # Parameter autonomous, bridge Gazebo, layout, & config RViz2
    │   ├── launch/                 # File launch: a.launch.py, b.launch.py, simulation.launch.py
    │   ├── meshes/                 # Model 3D (.STL) base, imu, l_wheel, r_wheel
    │   ├── scripts/                # Node Python: controller, vision, simulation, visualize
    │   ├── src/                    # Plugin C++ RViz2 (capture_notification.cpp)
    │   ├── urdf/                   # Deskripsi robot asrc_robot.urdf
    │   └── worlds/                 # Arena Gazebo lintasan_a.sdf & lintasan_b.sdf
    └── strategy/                   # Paket terpisah (kerangka pengembangan untuk robot fisik)
        ├── config/                 # Konfigurasi parameter autonomous robot asli
        ├── launch/                 # Launch tanpa Gazebo (use_sim_time:=false)
        ├── scripts/                # vision, vision_follow, image_servo.py, gap_assist.py, keyboard, move
        └── tests/                  # Unit test & safety check tanpa simulator
```

---

## 🚀 8. Cara Clone, Build, & Menjalankan Simulasi

### Prasyarat Sistem
- **OS:** Ubuntu 24.04 LTS
- **ROS 2:** Jazzy Jalisco (`/opt/ros/jazzy`)
- **Simulator:** Gazebo Harmonic (`ros-jazzy-ros-gz-sim`, `ros-jazzy-ros-gz-bridge`)
- **Visualisasi & Vision:** RViz2, Python 3, OpenCV (`cv_bridge`, `numpy`)

### Langkah 1 — Clone & Build Workspace
```bash
git clone https://github.com/fairus1702/RET502-ATS_Arsitektur_Sistem_Robot_Cerdas.git asrc
cd asrc
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```
*(Setiap membuka terminal baru, jalankan `source /opt/ros/jazzy/setup.bash` dan `source install/setup.bash` di dalam folder `asrc`.)*

### Langkah 2 — Menjalankan Simulasi
Pilih salah satu lintasan:
```bash
# Menjalankan Lintasan A
ros2 launch simulation a.launch.py

# ATAU menjalankan Lintasan B
ros2 launch simulation b.launch.py
```
> **Penting:** Hanya jalankan satu simulasi dalam satu waktu. Hentikan simulasi yang aktif dengan **`Ctrl + C`** sebelum berganti ke lintasan lain.

### Langkah 3 — Opsi Argumen Launch (Jika Ingin Lebih Ringan)
Jika laptop terasa berat (RTF turun) saat menampilkan banyak jendela sekaligus, Anda bisa menonaktifkan sebagian tampilan:
```bash
# Matikan jendela preview OpenCV (kamera tetap tampil di panel RViz2)
ros2 launch simulation b.launch.py camera_window:=false

# Jalankan Gazebo tanpa GUI (headless) — RTF jauh lebih cepat, tetap tampil di RViz2
ros2 launch simulation b.launch.py gui:=false

# Matikan RViz2 saja
ros2 launch simulation a.launch.py rviz:=false
```

### Langkah 4 — Monitoring Topic (Opsional)
Di terminal baru (setelah `source install/setup.bash`):
```bash
# Melihat semua topic yang sedang aktif
ros2 topic list

# Memantau status misi & aksi robot secara real-time
ros2 topic echo /autonomous/status

# Memantau event penyimpanan foto kotak
ros2 topic echo /camera/captures
```

---

## 🔧 9. Catatan Paket `strategy` (Persiapan Robot Fisik)

Paket `src/strategy` disiapkan terpisah dari `src/simulation` untuk pengembangan ke robot fisik pada tahap berikutnya:
- Tidak menjalankan Gazebo/RViz dan memakai waktu nyata (`use_sim_time:=false`).
- Membutuhkan driver hardware terpisah yang mempublikasikan `/camera/image_raw`, `/camera/camera_info`, `/imu/data`, dan `/odom`, serta menerima `/autonomous/cmd_vel`.
- Contoh perintah menjalankan pada robot fisik (topic dapat di-remap):
  ```bash
  ros2 launch strategy a.launch.py cmd_vel_topic:=/cmd_vel image_topic:=/webcam/image_raw camera_info_topic:=/webcam/camera_info
  ```
- Pengujian logika tanpa simulator dapat dijalankan menggunakan `pytest` di `src/strategy/tests/`.
