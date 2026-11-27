# Arsitektur Sistem Omni-3X — ESP32-S3 + Raspberry Pi 3 B+ + Laptop

- **Versi dokumen:** 2.0 (desain baru, menggantikan desain Nav2-terpusat)
- **Tanggal:** 2026-11-26
- **Status:** spesifikasi untuk implementasi
- **Dokumen terkait:** `PRD.md` (kebutuhan), `DESIGN.md` (detail teknis), `AGENTS.md` (panduan agen implementator), `KALIBRASI.md` (bring-up & kalibrasi lapangan)

---

## 1. Ringkasan

Sistem terdiri dari tiga pihak dengan pembagian otoritas yang tegas:

| Pihak | Otoritas | Perangkat keras | Perangkat lunak |
|---|---|---|---|
| **ESP32-S3** | Gerak, navigasi preset, obstacle onboard, aktuator gripper | BNO055, 3× ultrasonik, 3× IR, motor omni, solenoid gripper | Firmware PlatformIO (`omni3x_ros`) |
| **Raspberry Pi 3 B+** | Vision & keputusan misi | Kamera CSI, USB UART ke ESP | ROS 2 Jazzy (bridge, vision, mission) |
| **Laptop** | Inferensi model + tampilan | — | ROS 2 Jazzy + ONNX Runtime + RViz2 |

**Prinsip inti:** ESP adalah pemilik gerak (motion authority). Pi tidak pernah bernavigasi sendiri; Pi hanya memberi koreksi kecepatan saat ESP menahan di waypoint vision, dan memberi koordinat obstacle. Laptop hanya melakukan inferensi kotak dan visualisasi.

> Jalur **ESP ↔ Pi** memakai **JSON serial 460800 baud**, bukan ROS.
> Jalur **Pi ↔ laptop** memakai **ROS 2 Jazzy / DDS**.

---

## 2. Perubahan besar dari desain lama (v1)

Desain lama (`omni_ws_Raspi_v2` apa adanya) memiliki karakteristik:

- Pi menjalankan **Nav2** dan mengirim `/cmd_vel`; ESP menjadi **velocity follower** dalam `ros mode`.
- `ros on` dan preset internal ESP **saling eksklusif** (`rosmode.cpp`, `main.cpp`).
- Vision tidak bisa memengaruhi gerak ESP; `/vision/scan` hanya dikonsumsi Nav2.
- Tidak ada sinyal "waypoint tercapai" di status ringkas `s`.

Desain v2 (dokumen ini) mengubah hal tersebut:

1. **ESP menjalankan preset waypoint sendiri**; Pi tidak memakai Nav2.
2. Ditambahkan state **`HOLD_VISION`** di firmware: ESP berhenti di waypoint ber-flag visi, menerima `vel` dari Pi, lalu `release` untuk melanjutkan rute.
3. Pi mengirim **koordinat obstacle** hasil vision; ESP menggabungkannya dengan ultrasonik/IR di `navStep()`.
4. Status ringkas dinaikkan ke **protokol v2** (`pv=2`) dengan field `wp`, `ph`, `h`, `ar`.
5. Inferensi kotak **dipindah ke laptop**; Pi hanya menangkap & mengirim gambar.
6. **Nav2 dinonaktifkan** di Pi (menghemat RAM 1 GB dan CPU).

---

## 3. Aktor & pembagian otoritas

| Fungsi | Pemilik | Catatan |
|---|---|---|
| Rute/preset waypoint | ESP | `navigation.cpp`, 16 waypoint, 4 rute, langkah gripper `101/102` |
| Hindar obstacle reaktif | ESP | Ultrasonik + IR onboard; ditambah obstacle visi saat ada |
| Batas kecepatan akhir | ESP | Clamp + slew + pembatas ultrasonik |
| Deteksi obstacle visual | Pi | `floor_seg` → `/vision/obstacles` |
| Deteksi & pose kotak | Laptop | ONNX → `/box/tracks` |
| Penyelarasan (servo) ke kotak | Pi | PI loop di `align_core.py`, keluaran `vel` |
| Keputusan grip | Pi | Kirim `grip`, verifikasi `gp` |
| Aktuasi gripper | ESP | `gripper.cpp` |
| E-stop / safety trip | ESP | Selalu menang atas perintah Pi |
| Visualisasi | Laptop | RViz2 |

---

## 4. Topologi jaringan (opsi A — default)

```
┌──────────────┐   USB tether (usb0, internet saja)   ┌──────────────┐
│  HP Android  │ ──────────────────────────────────── │  Raspberry   │
└──────────────┘                                      │   Pi 3 B+    │
                                                      │              │
┌──────────────┐   WiFi 5 GHz (SSID: OmniPi)          │  wlan0 AP    │
│   Laptop     │ ◄─────────────────────────────────── │ 192.168.50.1 │
│ 192.168.50.2 │        ROS 2 DDS, domain 0            └──────┬───────┘
└──────────────┘                                              │ USB UART
                                                              │ 460800
                                                       ┌──────┴───────┐
                                                       │  ESP32-S3    │
                                                       └──────────────┘
```

**Aturan jaringan:**

- Pi menjadi **WiFi Access Point 5 GHz** (SSID `OmniPi`, WPA2). Laptop join langsung ke Pi.
- Pi: `192.168.50.1/24`. Laptop: `192.168.50.2/24` (statis).
- HP di-USB-tether ke Pi (`usb0`) **hanya untuk internet** (apt, unduh model). **Bukan** jalur data ROS.
- DDS: `ROS_DOMAIN_ID=0`, `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`, `ROS_LOCALHOST_ONLY=0`.
- Karena satu subnet/L2, multicast DDS berjalan normal. Jika AP isolation mengganggu, aktifkan Fast DDS Discovery Server di Pi.

**Alternatif (opsi C):** Pi dan laptop sama-sama join hotspot WiFi HP (5 GHz). Syarat: AP isolation HP mati. Catat di `KALIBRASI.md` cara mengujinya.

**Catatan bandwidth:** kirim gambar **320×240, 10–15 fps, compressed** ke laptop. Ini jauh lebih ringan daripada gambar mentah resolusi penuh.

> **Jangan** memakai USB tether untuk Pi dan hotspot HP untuk laptop secara bersamaan: Android menempatkan keduanya di subnet berbeda (`192.168.42.x` vs `192.168.43.x`) dan DDS tidak akan melintas.

---

## 5. Diagram alur utama

```
Pi/Gamepad          ESP                         Pi (vision+FSM)          Laptop
   |                 |                                |                     |
   |--route_go------>|                                |                     |
   |                 | RUN_PRESET (navStep + US/IR)   |                     |
   |                 |<--------- obs (10 Hz) ---------|  floor_seg          |
   |                 |  gabung obstacle -> hindar     |                     |
   |                 |                                |                     |
   |                 | tiba WP vision=1               |                     |
   |                 |--- s{wp,h=1,ar} -------------->|                     |
   |                 |        HOLD_VISION             |-- gambar -------->  |
   |                 |<--------- vel (>=20 Hz) -------|  PI servo           |
   |                 |                                |<------- /box/tracks-|
   |                 |<--------- grip ---------------|                     |
   |                 |--- s{gp=1} ------------------->|  verifikasi         |
   |                 |<--------- release ------------|                     |
   |                 | lanjut WP berikutnya           |                     |
```

---

## 6. State machine

### 6.1 Sisi ESP (firmware)

```
IDLE
 └─(route_go / gamepad A-D)─→ RUN_PRESET
                                ├─ MOVING      : menuju waypoint, hindar obstacle
                                ├─ ROTATING    : putar ke yaw waypoint
                                ├─ VERIFY      : koreksi dinding (opsional)
                                ├─ GRIP        : langkah gripper rute (101/102)
                                └─ HOLD_VISION : berhenti di WP vision, terima vel
                                     └─(release)─→ lanjut step berikutnya
                                                  └─(step terakhir)─→ IDLE
```

- `HOLD_VISION` hanya dimasuki bila waypoint ber-flag `vision=1`.
- Saat hold, ESP tetap menjalankan clamp/slew dan pembatas ultrasonik.
- `release` melanjutkan ke step berikutnya; jika step terakhir → `navFinish()`.

### 6.2 Sisi Pi (mission FSM)

```
IDLE
 └─(operator arm + start)─→ TRAVEL
        ├─(status.h==1 && wp_id∈vision_wps)─→ FIND_BOX
        │        ├─(box stabil)─→ ALIGN
        │        │        ├─(konvergen)─→ GRIP
        │        │        │        ├─(gp==1)─→ RELEASE ─→ TRAVEL
        │        │        │        └─(gagal)─→ HOLD/abort
        │        │        └─(error/lost)─→ FIND_BOX
        │        └─(timeout)─→ RELEASE (skip WP) ─→ TRAVEL
        └─(arrival terakhir)─→ DONE
```

---

## 7. Alur data

### 7.1 Serial ESP ↔ Pi (JSON per baris, 460800 baud)

| Arah | Pesan | Isi penting |
|---|---|---|
| ESP → Pi | `o` | odometri 50 Hz |
| ESP → Pi | `s` | status 10 Hz (v2: + `wp`, `ph`, `h`, `ar`) |
| Pi → ESP | `vel` | `vx`, `vy` (cm/s), `w` (deg/s), `ap` |
| Pi → ESP | `route_go` | mulai rute (0..3) |
| Pi → ESP | `release` | keluar `HOLD_VISION`, lanjut rute |
| Pi → ESP | `obs` | koordinat obstacle body-frame |
| Pi → ESP | `grip` | buka/tutup gripper |
| Pi → ESP | `stop` / `resume` / `odom_reset` | safety & reset |
| Pi → ESP | `hb` | heartbeat (implisit: setiap JSON valid) |

Detail lengkap di `DESIGN.md` §3.

### 7.2 ROS 2 Pi ↔ laptop

| Topik | Tipe | Arah | Keterangan |
|---|---|---|---|
| `/camera/image_rect` | `sensor_msgs/Image` (compressed) | Pi → laptop | input inferensi |
| `/camera/camera_info_rect` | `sensor_msgs/CameraInfo` | Pi → laptop | intrinsik |
| `/box/tracks` | `omni_interfaces/BoxTrackArray` | laptop → Pi | hasil deteksi & pose |
| `/vision/obstacles` | `omni_interfaces/VisionObstacleArray` | Pi (lokal) | dasar pesan `obs` |
| `/vision/scan` | `sensor_msgs/LaserScan` | Pi | monitoring |
| `/robot/status` | `omni_interfaces/Status` (v2) | Pi → laptop | status ESP |
| `/odom_raw` | `nav_msgs/Odometry` | Pi → laptop | odometri |
| `/imu/data` | `sensor_msgs/Imu` | Pi → laptop | IMU |
| `/range/front,left,right` | `sensor_msgs/Range` | Pi → laptop | ultrasonik |
| `/cmd_vel` | `geometry_msgs/Twist` | Pi (mission) | dasar pesan `vel` |
| `/estop` | `std_msgs/Empty` | Pi | stop |

---

## 8. Prinsip keselamatan

1. **ESP selalu berwenang berhenti.** E-stop, trip, gamepad override, dan kehilangan heartbeat menghentikan gerak tanpa menunggu Pi.
2. **Hold fail-safe.** `HOLD_VISION` keluar sendiri bila tidak ada aktivitas non-nol (vel/grip) selama 8 s: ESP melanjutkan rute (`release` implisit), tidak macet. Bila heartbeat hilang 1000 ms, trip, atau E-stop: ESP berhenti dan membatalkan rute (`navCancel`).
3. **Vel basi = nol.** Perintah `vel` lebih tua dari 200 ms dianggap nol.
4. **Obstacle basi dibuang.** Koordinat visi lebih tua dari 500 ms diabaikan.
5. **Inferensi mati = skip WP.** Jika `/box/tracks` tidak muncul sampai timeout, Pi mengirim `release` (skip), robot lanjut.
6. **`resume` hanya oleh manusia.** Perangkat lunak tidak pernah memanggil `resume` otomatis.
7. **Gripper diverifikasi.** Pi baru `release` setelah `s.gp==1` (atau sesuai kebijakan).
8. **Arm latch.** Setelah trip/override, misi menolak goal sampai operator memanggil `~/arm` lagi.

---

## 9. Ringkasan perubahan per komponen

| Komponen | Perubahan |
|---|---|
| Firmware ESP | `pv=2`, flag `vision` di Waypoint, state `HOLD_VISION`, command `route_go`/`release`/`obs`, injeksi obstacle ke `navStep`, migrasi NVS |
| Bridge Pi | Parse status v2, service `start_route`/`release_hold`, subscriber `/vision/obstacles` → `obs` |
| `omni_interfaces` | `Status` diperluas; pesan `VisionObstacle{,Array}` baru |
| Vision Pi | `floor_seg` publish `/vision/obstacles`; `box_detector` dipindah ke laptop |
| Mission Pi | FSM baru tanpa Nav2; servo via `/cmd_vel`/`align_core.py` |
| Laptop | Package `omni_infer` (ONNX Runtime) + RViz2 |
| Launch | `real_vision.launch.py` tanpa Nav2 & `box_detector` |

Daftar file & fungsi yang harus diubah ada di `DESIGN.md` §8.

---

## 10. Glosarium

| Istilah | Arti |
|---|---|
| **WP** | Waypoint |
| **HOLD_VISION** | State ESP berhenti di waypoint visi dan menerima `vel` dari Pi |
| **`ap`** | Flag approach: melonggarkan batas depan ultrasonik saat mendekat |
| **`pv`** | Protocol version |
| **body-frame firmware** | `x` = kanan, `y` = depan (cm) |
| **base_link (ROS)** | `x` = depan, `y` = kiri (m) |
| **DDS** | Data Distribution Service, transport ROS 2 |
