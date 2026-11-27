# PRD — Omni-3X: Vision-Assisted Waypoint Robot

- **Versi:** 2.0
- **Tanggal:** 2026-11-26
- **Status:** disetujui untuk implementasi
- **Dokumen terkait:** `Arsitektur.md`, `DESIGN.md`, `AGENTS.md`, `KALIBRASI.md`

---

## 1. Latar belakang & masalah

Firmware ESP32-S3 Omni-3X sudah memiliki navigasi preset waypoint yang lengkap: 16 waypoint, 4 rute (A–D), deteksi tiba, rotasi yaw, koreksi dinding, langkah gripper, dan hindar obstacle reaktif berbasis ultrasonik/IR.

Workspace ROS yang ada (v1) mengasumsikan hal yang berbeda: Pi menjalankan Nav2 dan mengendalikan seluruh gerak lewat `/cmd_vel`, sedangkan ESP hanya menjadi pengikut kecepatan saat `ros mode`. Selain itu:

- `ros mode` dan preset ESP **saling eksklusif**.
- Tidak ada mekanisme "berhenti di waypoint, tunggu visi, lalu lanjut".
- Vision tidak dapat memengaruhi gerak ESP.
- Status ringkas tidak memberi tahu Pi bahwa waypoint telah tercapai.

Pengguna ingin mempertahankan navigasi preset di ESP, dan memakai Raspberry Pi **hanya untuk vision dan keputusan otonom**: obstacle saat berjalan, pencarian kotak, dan penyelarasan gripper yang presisi.

---

## 2. Tujuan

1. ESP tetap menjadi pemilik gerak dan navigasi waypoint.
2. Pi menjalankan vision dan FSM keputusan, bukan Nav2.
3. Di waypoint tertentu, ESP berhenti dan menyerahkan kendali kecepatan sementara kepada Pi untuk penyelarasan visual.
4. Setelah gripper bekerja, ESP melanjutkan rute preset secara otomatis.
5. Inferensi kotak dijalankan di laptop untuk menghemat RAM/CPU Pi 3 B+.
6. Semua perilaku aman saat jaringan, inferensi, atau heartbeat gagal.

---

## 3. Pengguna & lingkungan

| Aspek | Kondisi |
|---|---|
| Pengguna | Operator tunggal di lapangan, tanpa HMI di robot |
| Robot | Omni-3X, ESP32-S3, motor omni, gripper solenoid |
| Komputer onboard | Raspberry Pi 3 B+ (1 GB RAM), kamera CSI |
| Laptop | Ubuntu 24.04 + ROS 2 Jazzy, sebagai inferensi + RViz |
| Jaringan | Pi sebagai AP 5 GHz; laptop join; HP USB-tether ke Pi hanya untuk internet |
| Lingkungan | Lantai datar, kotak target `earth_box` dan `sky_box` |

---

## 4. Skenario utama

### S1 — Jalan ke waypoint dengan obstacle
1. Operator meng-arm misi dan memulai rute (dari Pi atau gamepad).
2. ESP berjalan sesuai preset.
3. Pi menjalankan `floor_seg` dan mengirim koordinat obstacle ke ESP.
4. ESP menggabungkan obstacle visi dengan ultrasonik/IR dan menghindar.
5. Sampai di waypoint non-visi, ESP terus berjalan tanpa berhenti (pass-through).

### S2 — Waypoint vision: cari dan selaraskan kotak
1. ESP tiba di waypoint ber-flag `vision=1`, berhenti dan mengirim `h=1`, `wp_id`.
2. Pi mengenali hold, meminta inferensi ke laptop.
3. Laptop mengirim `/box/tracks` (pose kotak di `base_link`).
4. Pi menjalankan servo PI dan mengirim `vel` ke ESP (dengan `ap=1`).
5. Setelah lateral, jarak, dan yaw dalam toleransi, Pi mengirim `grip`.
6. Pi memverifikasi `gp==1`.

### S3 — Lanjut otomatis setelah grip
1. Setelah grip terverifikasi, Pi mengirim `release`.
2. ESP melanjutkan ke langkah rute berikutnya.
3. Jika itu langkah terakhir, rute selesai dan ESP kembali `IDLE`.

### S4 — Kotak tidak ditemukan
1. Inferensi tidak menghasilkan track stabil sampai timeout (default 8 s).
2. Pi mengirim `release` (skip waypoint).
3. ESP melanjutkan rute. Tidak ada robot yang macet.

### S5 — Gangguan jaringan / inferensi
1. Laptop putus atau inferensi berhenti.
2. Tidak ada `/box/tracks`; Pi timeout → `release` → rute lanjut.
3. Jika link Pi↔ESP putus, ESP keluar dari hold karena heartbeat (1000 ms) dan berhenti/aman.

### S6 — E-stop / trip
1. Operator menekan E-stop/gamepad override atau safety trip aktif.
2. ESP seketika berhenti, keluar dari hold/ROS.
3. Misi membatalkan goal dan menolak goal baru sampai operator meng-arm ulang.

---

## 5. Kebutuhan fungsional

| ID | Kebutuhan | Prioritas |
|---|---|---|
| FR-01 | ESP menjalankan preset/rute internal tanpa bergantung pada Pi untuk navigasi | Wajib |
| FR-02 | ESP mendukung flag `vision` per waypoint | Wajib |
| FR-03 | ESP memasuki `HOLD_VISION` di waypoint vision dan melaporkannya di status `s` | Wajib |
| FR-04 | Saat hold, ESP menerima `vel` dari Pi tanpa masuk `ros mode` penuh | Wajib |
| FR-05 | Pi dapat memulai rute (`route_go`) dan melepas hold (`release`) | Wajib |
| FR-06 | Pi mengirim koordinat obstacle ke ESP; ESP menggabungkannya dengan sensor onboard | Wajib |
| FR-07 | Pi menjalankan servo PI ke kotak dan mengirim `vel` ≥20 Hz | Wajib |
| FR-08 | Pi mengirim `grip` dan memverifikasi status gripper | Wajib |
| FR-09 | Setelah grip terverifikasi, Pi mengirim `release` otomatis | Wajib |
| FR-10 | Bila kotak tidak ditemukan sampai timeout, Pi mengirim `release` (skip WP) | Wajib |
| FR-11 | Laptop menjalankan inferensi ONNX dan mempublikasikan `/box/tracks` | Wajib |
| FR-12 | RViz di laptop menampilkan odom, status, scan, gambar, dan track | Sebaiknya |
| FR-13 | Status `s` v2 memuat `wp`, `ph`, `h`, `ar` | Wajib |
| FR-14 | Rute dapat dimulai dari Pi maupun gamepad | Wajib |
| FR-15 | Target kotak: `earth_box` dan `sky_box`, pilih yang paling stabil & terdekat | Wajib |
| FR-16 | E-stop/trip/override selalu menghentikan robot | Wajib |
| FR-17 | Hold keluar otomatis bila tidak ada aktivitas / heartbeat hilang | Wajib |
| FR-18 | `resume` hanya boleh dipanggil manusia | Wajib |
| FR-19 | Nav2 tidak dijalankan di Pi | Wajib |
| FR-20 | Protokol v2 tetap kompatibel-baca dengan v1 (lihat `DESIGN.md` §11) | Sebaiknya |

---

## 6. Kebutuhan non-fungsional

| ID | Kebutuhan | Target |
|---|---|---|
| NFR-01 | Frekuensi odometri ESP | 50 Hz |
| NFR-02 | Frekuensi status ESP | 10 Hz |
| NFR-03 | Frekuensi `vel` saat hold | ≥ 20 Hz |
| NFR-04 | Timeout `vel` | 200 ms → nol |
| NFR-05 | Timeout heartbeat | 1000 ms → keluar hold/ROS |
| NFR-06 | Timeout hold tanpa aktivitas | 8 s → `release` |
| NFR-07 | Timeout obstacle visi | 500 ms → dibuang |
| NFR-08 | Latensi Pi→ESP (vel) | < 20 ms (target) |
| NFR-09 | Gambar ke laptop | 320×240, 10–15 fps, compressed |
| NFR-10 | RAM Pi saat misi | < 700 MB terpakai (sisakan ≥ 150 MB) |
| NFR-11 | Waktu boot Pi sampai misi siap | < 90 s |
| NFR-12 | Jaringan | Satu subnet, DDS multicast atau Discovery Server |
| NFR-13 | Keamanan jaringan | WPA2 pada AP Pi |

---

## 7. Definisi selesai (acceptance)

Implementasi dinyatakan selesai jika semua kriteria berikut terbukti:

1. **Protokol v2:** `s` memuat `wp`, `ph`, `h`, `ar`; bridge mem-parse dan mempublikasikan `Status` yang diperluas.
2. **Hold:** ESP memasuki `HOLD_VISION` hanya di WP ber-flag `vision=1`, dan status menunjukkan `h=1` + `wp_id` benar.
3. **Rute:** `route_go` dari Pi memulai rute; gamepad juga memulai rute.
4. **Obstacle:** menyuntikkan obstacle visi mengubah perilaku kecepatan/hindar ESP (dibuktikan dengan uji terkontrol).
5. **Servo:** Pi menyelaraskan robot ke kotak sintetis dengan error lateral/yaw/jarak di bawah toleransi.
6. **Grip & release:** `grip` mengubah `gp`; setelah verifikasi, `release` melanjutkan rute.
7. **Timeout:** tanpa kotak, Pi mengirim `release` dan rute lanjut (robot tidak macet).
8. **Safety:** E-stop, trip, dan link loss menghentikan robot; hold keluar sendiri.
9. **Tanpa Nav2:** tidak ada `nav2_*` yang berjalan di Pi; `/cmd_vel` hanya dari mission.
10. **Dokumentasi:** `Arsitektur.md`, `DESIGN.md`, `AGENTS.md`, `KALIBRASI.md` konsisten dengan kode.

---

## 8. Di luar ruang lingkup

- SLAM / pemetaan otomatis.
- Navigasi dinamis bebas (Nav2) di Pi.
- Multi-robot.
- Deteksi objek selain `earth_box`/`sky_box`.
- Antarmuka web/HMI di robot.
- Kalibrasi otomatis kamera.

---

## 9. Risiko

| Risiko | Dampak | Mitigasi |
|---|---|---|
| Pi 3 B+ 1 GB kehabisan RAM | OOM, misi berhenti | tanpa Nav2, image kecil, zram, pantau `free -h` |
| WiFi 5 GHz tidak stabil | topik putus | AP Pi jarak dekat, compressed image, Discovery Server |
| Model ONNX belum ada | tidak ada `/box/tracks` | sediakan model; sampai itu, uji dengan deteksi palsu |
| Kalibrasi kamera belum | pose kotak salah | ikuti `KALIBRASI.md` sebelum uji servo |
| AP isolation HP (opsi C) | Pi↔laptop tidak terlihat | pakai opsi A default |
| Gangguan USB tether | Pi kehilangan internet | tidak memengaruhi jalur data; misi tetap jalan |
| `pv` tidak cocok | bridge menolak `o`/`vel` | bridge & firmware harus sama-sama v2 |

---

## 10. Fase implementasi

| Fase | Isi | Bukti |
|---|---|---|
| F0 | Dokumen & protokol v2 disepakati | dokumen ini |
| F1 | Firmware: flag vision, `HOLD_VISION`, command baru, status v2, host test | host test lulus |
| F2 | Bridge Pi: parse v2, service baru, `obs` | `ros2 topic echo /robot/status` |
| F3 | Vision Pi: `/vision/obstacles`, stream gambar | RViz menampilkan scan |
| F4 | Laptop: `omni_infer` → `/box/tracks` | track stabil pada kotak |
| F5 | Mission Pi: FSM hold/servo/grip/release | uji servo & grip |
| F6 | Integrasi lapangan & safety | semua acceptance lulus |
