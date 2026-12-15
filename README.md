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

[Deskripsi](#-1-deskripsi-proyek--batasan-ats) · [Video & Preview](#-2-video-simulasi--preview-tampilan) · [Arsitektur](#-3-arsitektur-sistem-low-level-middleware-high-level) · [Topic ROS 2](#-4-antarmuka-komunikasi-ros-2) · [Segmentasi Warna](#-5-segmentasi-warna-hsv--deteksi-objek) · [Hasil Percobaan](#-8-hasil-percobaan-setelah-clone--dokumentasi-capture) · [Cara Menjalankan](#-10-cara-clone-build--menjalankan-simulasi)

</div>

---

## 📋 Daftar Isi

1. [Deskripsi Proyek & Batasan ATS](#-1-deskripsi-proyek--batasan-ats)
2. [Video Simulasi & Preview Tampilan](#-2-video-simulasi--preview-tampilan)
3. [Arsitektur Sistem (Low-Level, Middleware, High-Level)](#-3-arsitektur-sistem-low-level-middleware-high-level)
4. [Antarmuka Komunikasi ROS 2](#-4-antarmuka-komunikasi-ros-2)
5. [Segmentasi Warna (HSV) & Deteksi Objek](#-5-segmentasi-warna-hsv--deteksi-objek)
6. [Kontrol Gerak, State Machine & Mekanisme Keamanan](#-6-kontrol-gerak-state-machine--mekanisme-keamanan)
7. [Struktur Repository](#-7-struktur-repository)
8. [Hasil Percobaan Setelah Clone & Dokumentasi Capture](#-8-hasil-percobaan-setelah-clone--dokumentasi-capture)
9. [Catatan Paket `strategy` (Persiapan Robot Fisik)](#-9-catatan-paket-strategy-persiapan-robot-fisik)
10. [Cara Clone, Build, & Menjalankan Simulasi](#-10-cara-clone-build--menjalankan-simulasi)
11. [Referensi & Atribusi](#-11-referensi--atribusi)

---

## 🎯 1. Deskripsi Proyek & Batasan ATS

Repository ini berisi implementasi **simulasi robot bergerak otonom** (*differential drive* — `asrc_robot`) menggunakan **ROS 2 Jazzy**, **Gazebo Harmonic**, dan **RViz2** pada arena berukuran **3 × 3 meter** (Lintasan A dan Lintasan B).

> **Catatan Batasan ATS:**
> Proyek pada tahap **ATS** ini masih dijalankan sepenuhnya dalam **lingkungan simulasi** (belum diujicobakan ke perangkat keras / robot fisik). Meski demikian, struktur kode sudah memisahkan paket `simulation` (khusus simulasi Gazebo/RViz) dan paket `strategy` (kerangka terpisah yang disiapkan untuk integrasi driver hardware robot asli pada tahap lanjutan).

### Tujuan Misi Robot
1. Melintasi **10 gerbang bola merah–hijau** secara berurutan dari titik *start* hanya mengandalkan kamera depan dan sensor IMU (tanpa membaca koordinat objek dari simulator).
2. Setelah gerbang ke-10, robot memotret **kotak biru** terlebih dahulu lalu **kotak hijau** secara berurutan (file JPG berstempel waktu tersimpan otomatis di `src/simulation/captures/`).
3. Melewati celah di antara kotak biru dan kotak hijau menuju zona akhir.
4. Melakukan **docking** tepat di depan formasi **3 bola biru** pada titik *finish*, lalu berhenti penuh (`COMPLETED`).

### Spesifikasi Robot & Lingkungan Simulasi
| Kategori | Parameter | Nilai Konfigurasi |
|---|---|---|
| Mekanik | Tipe penggerak | Differential drive (`gz::sim::systems::DiffDrive`) |
| Mekanik | Jari-jari / diameter roda | `34 mm` / `68 mm` (`0.034 m`) |
| Mekanik | Jarak antar roda (*wheel separation*) | `151.89 mm` (`0.15189 m`) |
| Arena | Ukuran arena | `3 × 3 m` (Lintasan A dan Lintasan B) |
| Arena | Lebar nominal gerbang | `0.34 m` |
| Kamera | Resolusi & *update rate* | `1280 × 720` px, `15 Hz`, FOV horizontal `1.4338 rad` (~82.15°) |
| Sensor IMU | *Update rate* | `100 Hz` (orientasi quaternion & kecepatan sudut *gyro* sumbu-Z) |
| Odometri | *Update rate* | `30 Hz` (`/odom` untuk bantuan lokal, `/ground_truth/odom` untuk visualisasi) |
| Strategi | Timer kontrol | `0.05 s` (`20 Hz` nominal) |
| Strategi | Kecepatan linear utama | `0.10 m/s` (batas parameter referensi: `> 0` s/d `0.15 m/s`) |
| Pengaman | Batas controller | Linear `±0.30 m/s`, Angular `±1.50 rad/s`, timeout `0.5 s` |

*Sumber spesifikasi: [`asrc_robot.urdf`](src/simulation/urdf/asrc_robot.urdf), [`layout.json`](src/simulation/config/layout.json), dan [`simulation`](src/simulation/scripts/simulation).*

---

## 🎥 2. Video Simulasi & Preview Tampilan

### Video Rekaman Simulasi (Google Drive)
- **Link Video Simulasi:** [Folder Video Simulasi ASRC (Google Drive)](https://drive.google.com/drive/folders/1fJKLmsQa74w7ABtSRfAysmyeChL9g5rd?usp=sharing)

> **Klarifikasi Durasi Video (~7 menit vs ~3,5 menit):**
> Kecepatan gerak robot pada simulasi berjalan normal sesuai konfigurasi proyek (**`0.10 m/s`**, dengan perlambatan presisi `0.025–0.055 m/s` saat masuk gerbang sudut, pemotretan kotak, dan docking). Di dalam waktu simulasi (*sim time*), satu kali lintasan selesai dalam **± 3,5–4 menit**.
> Pada video rekaman di laptop ini, durasi waktu nyata terlihat menjadi sekitar **7 menit** karena **Real-Time Factor (RTF) Gazebo turun ke ~50–54%** akibat komputer merender **Gazebo GUI, RViz2, jendela OpenCV, dan perekaman layar** secara bersamaan (1 detik waktu simulasi membutuhkan ~2 detik waktu nyata). Pada perangkat/laptop lain dengan beban grafis lebih ringan, basis kode yang sama dapat berjalan mendekati RTF 100% sehingga selesai dalam waktu nyata lebih singkat.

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

Arsitektur sistem membentuk **lingkar umpan balik tertutup (*closed feedback loop*)**: setiap gerakan robot mengubah tampilan pada kamera dan pembacaan IMU, yang kemudian dipakai untuk menghitung perintah kecepatan berikutnya. Pemisahan komponen membuat persepsi, logika misi, dan keamanan kontrol dapat diamati secara terpisah.

```mermaid
flowchart TD
    G["Gazebo: robot dan lingkungan\n(lintasan_a/b.sdf + asrc_robot.urdf)"] --> B["ROS-Gazebo Bridge\n(ros_gz_bridge / bridge.yaml)"]
    B -->|"Image dan CameraInfo"| V["Vision node\n(scripts/vision)"]
    B -->|"IMU dan odometri opsional"| S["Simulation strategy node\n(scripts/simulation)"]
    V -->|"Deteksi objek & event foto"| S
    S -->|"Status misi & izin capture"| V
    S -->|"Autonomous Twist"| C["Robot controller\n(scripts/controller)"]
    C -->|"Twist terbatasi"| B
    B -->|"Perintah kecepatan motor"| G
    V --> P["Preview kamera beranotasi"]
    B --> R["Visualisasi & RViz2\n(scripts/visualize)"]
    V --> F["File JPG berstempel waktu"]
```

### Pembagian Lapisan Arsitektur

| Lapisan | Komponen | Tanggung Jawab | Implementasi |
|---|---|---|---|
| **Low-Level** | Simulator & Aktuator | Dinamika fisika robot *differential drive*, arena rintangan, sensor virtual (kamera, IMU, odometri) | [`asrc_robot.urdf`](src/simulation/urdf/asrc_robot.urdf), [`worlds/`](src/simulation/worlds/) |
| **Low-Level** | Safety Controller | Validasi nilai numerik, pembatas kecepatan (`0.30 m/s`, `1.50 rad/s`), dan *watchdog timeout* `0.5 s` | [`scripts/controller`](src/simulation/scripts/controller) |
| **Middleware** | ROS–Gazebo Bridge & TF | Menerjemahkan topic Gazebo ↔ ROS 2 (`/clock`, sensor, `cmd_vel`) dan transformasi frame URDF | [`config/bridge.yaml`](src/simulation/config/bridge.yaml), `robot_state_publisher` |
| **Middleware** | Visualisasi | Menampilkan model robot, jejak lintasan, marker arena, notifikasi foto di RViz2, dan preview OpenCV | [`scripts/visualize`](src/simulation/scripts/visualize), [`capture_notification.cpp`](src/simulation/src/capture_notification.cpp) |
| **High-Level** | Persepsi (`vision`) | Segmentasi warna HSV, klasifikasi bentuk bola/kotak, dan penyimpanan foto JPG berurutan | [`scripts/vision`](src/simulation/scripts/vision) |
| **High-Level** | Navigasi (`simulation`) | *Image-based visual servoing*, asosiasi gerbang, bantuan lokal celah, state machine misi, dan docking | [`scripts/simulation`](src/simulation/scripts/simulation) |

> **Catatan Integrasi Sensor:** Kamera mengekstrak fitur visual dari piksel gambar, IMU memberi orientasi *yaw* dan redaman laju putar (*gyro*), sedangkan odometri roda (`/odom`) hanya dipakai untuk bantuan manuver lokal saat berpindah foto (`PHOTO_TRANSFER`) dan melewati celah (`GAP_ASSIST`). Node `visualize` membaca `/ground_truth/odom` semata-mata untuk menggambar jejak di RViz2, bukan untuk navigasi. Proyek ini **tidak** menggunakan SLAM maupun *global path planning*.

---

## 📡 4. Antarmuka Komunikasi ROS 2

Seluruh komunikasi antarkomponen di dalam paket `simulation` berjalan melalui topic ROS 2 berikut (mengacu pada antarmuka komunikasi sistem yang sama pada [ASRC-Project-1#4](https://github.com/melanicandra/ASRC-Project-1#4-ros-2-communication-interfaces)):

| Topic | Tipe Pesan | Arah / Penggunaan | Fungsi |
|---|---|---|---|
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Gazebo Bridge → `vision` | Citra kamera mentah (`1280×720`, `15 Hz`) |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Gazebo Bridge → `vision` | Parameter intrinsik kamera (`fx, fy, cx, cy`) |
| `/imu/data` | `sensor_msgs/msg/Imu` | Gazebo Bridge → `simulation` | Orientasi dan kecepatan sudut (*yaw rate*) |
| `/odom` | `nav_msgs/msg/Odometry` | Gazebo Bridge → `simulation` | Odometri roda untuk bantuan manuver lokal |
| `/camera/detections` | `std_msgs/msg/String` | `vision` → `simulation` | Hasil deteksi objek dalam format JSON |
| `/camera/captures` | `std_msgs/msg/String` | `vision` → `simulation` & RViz | Event saat foto kotak biru/hijau mulai & selesai disimpan |
| `/camera/capture_status` | `std_msgs/msg/String` | `vision` → monitor | Status tahapan pemotretan (`WAITING_GATE`, `CAPTURING`, `DONE`) |
| `/autonomous/status` | `std_msgs/msg/String` | `simulation` → `vision` & monitor | Status misi, fase aktif, jumlah gerbang, dan izin capture |
| `/autonomous/cmd_vel` | `geometry_msgs/msg/Twist` | `simulation` → `controller` | Perintah kecepatan dari logika autonomous |
| `/robot/cmd_vel` | `geometry_msgs/msg/Twist` | `controller` → Gazebo Bridge | Perintah kecepatan terbatasi menuju aktuator Gazebo |
| `/camera/preview/image` | `sensor_msgs/msg/Image` | `vision` → `visualize` / RViz2 | Preview kamera `640×360` dengan anotasi *bounding box* |
| `/camera/detections/image` | `sensor_msgs/msg/Image` | `vision` → (opsional monitor) | Stream deteksi beranotasi resolusi penuh (aktif jika ada subscriber) |
| `/ground_truth/odom` | `nav_msgs/msg/Odometry` | Gazebo Bridge → `visualize` | Pose sebenarnya untuk jejak lintasan di RViz2 |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo Bridge → seluruh node | Sinkronisasi waktu simulasi (`use_sim_time`) |
| `/joint_states` | `sensor_msgs/msg/JointState` | Gazebo Bridge → `robot_state_publisher` | Status posisi/kecepatan joint roda |
| `/tf` | `tf2_msgs/msg/TFMessage` | Gazebo Bridge & `robot_state_publisher` → RViz2 | Transformasi koordinat antar-frame robot dan arena |
| `/rviz/robot_trail` | `nav_msgs/msg/Path` | `visualize` → RViz2 | Garis jejak lintasan robot |
| `/rviz/arena` | `visualization_msgs/msg/MarkerArray` | `visualize` → RViz2 | Marker 3D bola, kotak, dan arena 3×3 m |

**Detail teknis konfigurasi topic:**
- Di dalam source code-nya, node `controller` berlangganan topic `/cmd_vel`. File [`simulation.launch.py`](src/simulation/launch/simulation.launch.py) melakukan *remapping* `/cmd_vel` menjadi `/autonomous/cmd_vel` sehingga terhubung langsung ke node `simulation` tanpa mengubah kode `controller`.
- Topic `/autonomous/status`, `/camera/captures`, dan `/camera/capture_status` memakai QoS **`TRANSIENT_LOCAL`**, sehingga subscriber yang baru bergabung (atau plugin notifikasi RViz2) tetap menerima status terakhir.

---

## 🎨 5. Segmentasi Warna (HSV) & Deteksi Objek

Proses persepsi visual ditangani oleh fungsi `detect_objects()` di [src/simulation/scripts/vision](src/simulation/scripts/vision) murni dari data piksel gambar (tanpa jaringan saraf tiruan dan tanpa membaca pose objek dari Gazebo):

1. **Konversi `BGR` → `HSV`**
   Frame kamera diubah ke ruang warna **HSV (*Hue, Saturation, Value*)** karena lebih mudah memisahkan warna dari intensitas pencahayaan (skala OpenCV: `H: 0–179`, `S: 0–255`, `V: 0–255`).

2. **Thresholding Warna (`cv2.inRange`)**
   | Warna Objek | Hue (`H`) | Saturation (`S`) | Value (`V`) | Keterangan |
   |---|---|---|---|---|
   | **Merah** | `0–12` atau `168–179` | `100–255` | `65–255` | Dua rentang digabung karena Hue merah melingkar di ujung `0` & `179` |
   | **Hijau** | `35–90` | `90–255` | `45–255` | Bola gerbang hijau dan kotak hijau |
   | **Biru** | `95–135` | `100–255` | `45–255` | Kotak biru dan bola docking biru |

3. **Pembersihan Noise & Ekstraksi Kontur**
   - Mask dibersihkan dengan operasi morfologi `cv2.morphologyEx(..., cv2.MORPH_OPEN, kernel_3x3)` untuk membuang titik noise kecil.
   - Kontur diekstrak dengan `cv2.findContours`, lalu kontur dengan luas `< 18 px²`, keliling `<= 0`, atau lebar/tinggi bounding box `< 5 px` langsung dibuang.

4. **Klasifikasi Geometri (Bola vs Kotak)**
   Karena bola hijau dan kotak hijau memiliki warna yang sama, sistem membedakannya lewat bentuk kontur (`approxPolyDP`, *circularity*, *solidity*, *fill ratio*, dan rasio aspek `w/h`):
   - **Bola (`red_ball`, `green_ball`, `blue_ball`)**: jumlah sudut `>= 7`, `circularity >= 0.70`, `solidity >= 0.85`, dan rasio `0.65 <= w/h <= 1.45`.
   - **Kotak (`blue_box`, `green_box`)**: jumlah sudut `4–6`, `solidity >= 0.92`, `fill >= 0.72` (dengan aturan tambahan proporsi persegi/persegi panjang).

5. **Handshake Pemotretan Otomatis (JPG)**
   Node `vision` hanya memotret setelah gerbang 10/10 selesai dan `/autonomous/status` memberi izin (`capture_allowed_color`), serta target kotak terdeteksi stabil selama **3 frame berturut-turut**. Urutan wajibnya adalah **`box_biru_*.jpg`** terlebih dahulu, baru **`box_hijau_*.jpg`**.

---

## 🔄 6. Kontrol Gerak, State Machine & Mekanisme Keamanan

### State Machine Misi Autonomous
Node `simulation` memisahkan status misi utama (`WAITING`, `RUNNING`, `COMPLETED`, `FAULT`) dari fase manuver berikut:

```mermaid
stateDiagram-v2
    [*] --> WAITING : Menunggu IMU & Kamera valid
    WAITING --> GATES : Sensor siap
    GATES --> CLEAR_VIEW : Gerbang 1..9 lewat / belok tajam
    CLEAR_VIEW --> GATES : Maju pendek bersihkan FOV
    GATES --> BLUE_CAPTURE : Gerbang 10/10 terkonfirmasi
    BLUE_CAPTURE --> PHOTO_TRANSFER : box_biru_*.jpg tersimpan
    PHOTO_TRANSFER --> GREEN_CAPTURE : Pindah lokal (odom + IMU)
    GREEN_CAPTURE --> GAP_ASSIST : box_hijau_*.jpg tersimpan
    GAP_ASSIST --> DOCK : Melewati celah box (odom + IMU)
    DOCK --> COMPLETED : Sejajar di depan 3 bola biru (v=0, w=0)
    COMPLETED --> [*]
    GATES -.-> FAULT : Timeout / sensor putus / stall
    GAP_ASSIST -.-> FAULT : Odometri putus / stall
    DOCK -.-> FAULT : Target hilang > 35 dtk
```

### Kontrol Kecepatan Visual (`servo()`)
Untuk menjaga arah menuju target dengan redaman laju putar dari IMU:
- Kecepatan sudut: $\omega = \mathrm{clip}(2.4\,e - 0.60\,n - 0.10\,g,\,-0.65,\,0.65)$ (dengan $e$ = error sudut target, $n$ = normal gerbang, $g$ = laju yaw IMU).
- Kecepatan maju: $v = v_{\text{ref}}\,\max(0, \cos(e))^3$ saat $|e| < 0.65\text{ rad}$, sehingga robot otomatis melambat/berhenti untuk meluruskan arah sebelum maju.

### Mekanisme Keamanan Perangkat Lunak
| Proteksi | Perilaku yang Dikonfigurasi |
|---|---|
| Batas linear & angular `controller` | Maksimal `±0.30 m/s` dan `±1.50 rad/s` |
| *Command timeout* `controller` | Otomatis mengirim `Twist(0, 0)` jika tidak ada perintah baru selama `0.5 s` |
| Validasi numerik kecepatan | Mengabaikan nilai `NaN`/`Inf` dan memaksa kecepatan nol |
| Data IMU macet (*stale*) | Jeda gerak setelah `0.3 s`; masuk `FAULT` setelah `1.0 s` |
| Deteksi kamera macet (*stale*) | Jeda gerak setelah `0.6 s`; masuk `FAULT` setelah `3.0 s` |
| Pencarian target gagal | Masuk `FAULT` jika target tidak ditemukan selama `> 35 s` |
| Deteksi macet saat berputar (*turn-stall*) | Masuk `FAULT` jika perintah putar `> 0.25 rad/s` tidak menghasilkan rotasi IMU selama `> 3 s` |
| Batas waktu misi | Timeout keseluruhan misi `600 s` |

---

## 📁 7. Struktur Repository

```text
RET502-ATS_Arsitektur_Sistem_Robot_Cerdas/
├── .gitignore                      # Mengabaikan build/, install/, log/, __pycache__/
├── README.md                       # Dokumentasi utama proyek
├── docs/
│   └── images/                     # Screenshot hasil simulasi
│       ├── deteksi-awal-kamera.jpg
│       ├── simulasi-docking.jpg
│       └── simulasi-navigasi.jpg
└── src/
    ├── simulation/                 # Paket ROS 2 utama untuk simulasi Gazebo & RViz2
    │   ├── captures/               # Hasil foto JPG otomatis (box_biru_*.jpg & box_hijau_*.jpg)
    │   ├── config/                 # Parameter autonomous, bridge Gazebo, layout, & config RViz2
    │   ├── launch/                 # File launch: a.launch.py, b.launch.py, simulation.launch.py
    │   ├── meshes/                 # Model 3D (.STL): base, imu, l_wheel, r_wheel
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

## 🧪 8. Hasil Percobaan Setelah Clone & Dokumentasi Capture

Bagian ini mencatat apa yang benar-benar terjadi ketika workspace `asrc` di-build dan dijalankan setelah proses *clone* / pemasangan paket di laptop uji (dibandingkan dengan eksekusi basis kode yang sama pada perangkat rekan di [melanicandra/ASRC-Project-1](https://github.com/melanicandra/ASRC-Project-1)):

### Alur Kejadian Saat Simulasi Dijalankan (Lintasan B — Uji 15 Desember 2026)
1. **Inisialisasi (`WAITING` → `RUNNING: GATES`)**:
   Setelah menjalankan `ros2 launch simulation b.launch.py`, muncul 3 jendela sekaligus: **Gazebo Sim**, **RViz2** (beserta panel kamera robot & garis jejak kuning), dan **Kamera Robot B - OpenCV** dengan kotak deteksi `Bola merah` dan `Bola hijau`. Robot menunggu data IMU & kamera valid, lalu langsung mulai bergerak dari kotak start pada kecepatan dasar `0.10 m/s`.
2. **Navigasi 10 Gerbang (`GATES`)**:
   Robot mengenali pasangan bola merah–hijau secara bertahap (`Gerbang dipilih #1` s/d `#10`), meluruskan *heading* pada gerbang tikungan (`ENTRY` / `FACE` / `ACQUIRE`), dan mencatat kemajuan di terminal (`Gerbang image servo dilewati: 1/10` hingga `10/10`). Di RViz2, garis jejak kuning (`/rviz/robot_trail`) terlihat mengikuti lintasan memutar arena 3×3 m melewati seluruh gerbang.
3. **Pemotretan Kotak Biru & Hijau (`BLUE_CAPTURE` → `PHOTO_TRANSFER` → `GREEN_CAPTURE`)**:
   Begitu gerbang ke-10 lewat, robot maju sebentar (`CLEAR_VIEW`), lalu mengarah ke **kotak biru** terlebih dahulu dan berhenti sesaat untuk memotret. Setelah `box_biru_*.jpg` tersimpan, robot bermanuver lokal ke sisi kanan/depan **kotak hijau** menggunakan panduan odometri roda + IMU (`PHOTO_TRANSFER`) tanpa menoleh ulang ke kotak biru, lalu memotret `box_hijau_*.jpg`. Plugin RViz2 menampilkan notifikasi *"Foto kotak biru tersimpan"* dan *"Foto kotak hijau tersimpan"*.
4. **Melewati Celah & Docking (`GAP_ASSIST` → `DOCK` → `COMPLETED`)**:
   Setelah kedua foto selesai, node `simulation` berpindah ke fase `GAP_ASSIST` untuk melewati celah di antara kotak biru dan kotak hijau, kemudian masuk fase `DOCK`, memusatkan pandangan kamera ke **3 bola biru** di zona akhir, maju perlahan hingga jarak docking tercapai, menyelaraskan *heading* dengan IMU, lalu berhenti penuh.
5. **Pengaruh Spesifikasi Laptop Berbeda**:
   Meskipun source code identik dengan [melanicandra/ASRC-Project-1](https://github.com/melanicandra/ASRC-Project-1), pada laptop uji ini menjalankan Gazebo GUI + RViz2 + OpenCV + screencast secara paralel membuat **RTF Gazebo berada di ~50–54%**, sehingga waktu rekaman terasa ~7 menit padahal seluruh urutan logika dan durasi *sim time* (±3,5–4 menit) berjalan normal tanpa *timeout* atau *fault*.

### Dokumentasi Hasil Capture Asli (Uji Coba 15 Desember 2026)

| Target Ke-1: Kotak Biru (`box_biru`) | Target Ke-2: Kotak Hijau (`box_hijau`) |
| :---: | :---: |
| <img src="src/simulation/captures/box_biru_20261215_144804_177439.jpg" alt="Hasil capture kotak biru" width="100%"> | <img src="src/simulation/captures/box_hijau_20261215_144842_446583.jpg" alt="Hasil capture kotak hijau" width="100%"> |
| `box_biru_20261215_144804_177439.jpg` — Foto pertama saat robot sejajar menghadap kotak biru | `box_hijau_20261215_144842_446583.jpg` — Foto kedua setelah berpindah ke kotak hijau (tampak 3 bola biru docking di latar belakang) |

### Ringkasan Observasi Hasil Uji
| Aspek Pengujian | Kriteria Keberhasilan | Hasil Teramati (Uji 15 Des 2026) |
|---|---|---|
| Melewati gerbang | 10 gerbang bola merah–hijau terkonfirmasi | **Berhasil** (`10/10` tercapai tanpa menabrak bola) |
| Capture kotak biru | JPG valid tersimpan di `src/simulation/captures/` | **Berhasil** (`box_biru_20261215_144804_177439.jpg`) |
| Capture kotak hijau | JPG valid tersimpan **setelah** kotak biru | **Berhasil** (`box_hijau_20261215_144842_446583.jpg`) |
| Melewati celah box | Berpindah dari `GREEN_CAPTURE` → `GAP_ASSIST` → `DOCK` tanpa kontak | **Berhasil** (transisi ke `DOCK` tercatat di log) |
| Docking akhir | Robot mengarah lurus ke tengah 3 bola biru di area finish | **Berhasil** (posisi sejajar di depan 3 bola biru) |
| Durasi misi | Selesai di bawah batas `timeout = 600 s` (*sim time*) | **Berhasil** (*sim time* ±3,5–4 menit; *wall clock* ~7 menit di RTF ~50–54%) |

---

## 🔧 9. Catatan Paket `strategy` (Persiapan Robot Fisik)

Paket `src/strategy` disiapkan terpisah dari `src/simulation` untuk tahap lanjutan pada robot fisik:
- Tidak menjalankan Gazebo/RViz dan memakai waktu nyata (`use_sim_time:=false`).
- Membutuhkan driver hardware terpisah yang mempublikasikan `/camera/image_raw`, `/camera/camera_info`, `/imu/data`, dan `/odom`, serta menerima `/autonomous/cmd_vel`.
- Contoh menjalankan pada robot fisik (topic dapat di-remap):
  ```bash
  ros2 launch strategy a.launch.py cmd_vel_topic:=/cmd_vel image_topic:=/webcam/image_raw camera_info_topic:=/webcam/camera_info
  ```
- Pengujian unit logika tanpa simulator tersedia di `src/strategy/tests/` (`pytest`).

---

## 🚀 10. Cara Clone, Build, & Menjalankan Simulasi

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
> **Penting:** Hanya jalankan satu simulasi dalam satu domain ROS. Hentikan simulasi yang sedang berjalan dengan **`Ctrl + C`** sebelum berganti ke lintasan lain.

### Langkah 3 — Opsi Argumen Launch (Mempercepat RTF / Mengurangi Beban Grafis)
Jika laptop terasa berat (RTF turun ke ~50%) saat membuka semua tampilan sekaligus:
```bash
# Matikan jendela preview OpenCV (kamera tetap tampil di panel RViz2)
ros2 launch simulation b.launch.py camera_window:=false

# Jalankan Gazebo tanpa GUI (headless) — RTF naik mendekati 100%, visualisasi tetap tampil di RViz2
ros2 launch simulation b.launch.py gui:=false

# Matikan RViz2 saja
ros2 launch simulation a.launch.py rviz:=false
```

### Langkah 4 — Monitoring Topic ROS 2 (Opsional)
Di terminal baru (setelah `source install/setup.bash`):
```bash
# Melihat semua topic yang sedang aktif
ros2 topic list

# Memantau status misi & aksi robot secara real-time
ros2 topic echo /autonomous/status

# Memantau event penyimpanan foto kotak
ros2 topic echo /camera/captures

# Mengecek frekuensi frame kamera aktual
ros2 topic hz /camera/image_raw
```

---

## 📚 11. Referensi & Atribusi

- **Referensi Dokumentasi Rekan (Basis Proyek ASRC yang Sama di Perangkat Berbeda):**
  - [melanicandra/ASRC-Project-1](https://github.com/melanicandra/ASRC-Project-1) — khususnya bagian *System Architecture* dan *ROS 2 Communication Interfaces* (`#4-ros-2-communication-interfaces`) yang menjadi acuan penstrukturan antarmuka topic, spesifikasi teknis, dan mekanisme keamanan pada proyek ini.
- **Dokumentasi Teknis Resmi:**
  - [ROS 2 Jazzy Documentation](https://docs.ros.org/en/jazzy/)
  - [Gazebo Harmonic Documentation](https://gazebosim.org/docs/harmonic/)
  - [OpenCV Documentation](https://docs.opencv.org/4.x/)
- **Source & Atribusi Paket:**
  - Source simulasi: [`src/simulation/`](src/simulation/) | Source kerangka robot fisik: [`src/strategy/`](src/strategy/)
  - Manifest paket [`package.xml`](src/simulation/package.xml) mencantumkan **Wildan** sebagai *maintainer* asal paket dengan lisensi **BSD**.
