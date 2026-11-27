# AGENTS.md — Panduan Agen Implementator

- **Versi:** 2.0
- **Tanggal:** 2026-11-26
- **Baca dulu:** `Arsitektur.md` dan `DESIGN.md`
- **Dokumen lapangan:** `KALIBRASI.md`

Dokumen ini adalah kontrak kerja untuk agen AI (atau manusia) yang mengimplementasikan desain v2. Ikuti urutannya; jangan melompat fase.

---

## 1. Yang tidak boleh dilanggar

1. **ESP pemilik gerak.** Jangan menambahkan navigasi mandiri di Pi. Pi hanya memberi `vel` saat `hold`.
2. **Tanpa Nav2.** Jangan menjalankan atau menambah dependensi `nav2_*` di Pi.
3. **Tanpa rosserial/micro-ROS.** Jalur ESP↔Pi tetap JSON serial.
4. **Jangan ubah field protokol lama.** Field baru hanya ditambahkan; `pv` wajib dinaikkan bila format berubah.
5. **Jangan pernah memanggil `resume` otomatis.** Hanya operator/manusia.
6. **Fail-safe.** Setiap timeout harus berakhir pada berhenti atau `release`, bukan gerak tanpa batas.
7. **Jangan commit artefak.** `build/`, `install/`, `log/`, `.zip`, model besar, dan rekaman bag tidak masuk git.
8. **Jangan ubah angka lapangan di kode.** Semua ambang ada di `config/*.yaml` atau `config.h` yang jelas.

---

## 2. Peta repositori (path benar)

```
Documents/Omni/OmniROS/
├── omni3x_ros/omni3x/            # firmware ESP32-S3 (PlatformIO)
│   ├── include/config.h
│   ├── src/{navigation,rosmode,webui,main,gripper,...}.{h,cpp}
│   ├── host_test/                 # tes host (tanpa hardware)
│   └── platformio.ini             # env: omni3x
├── omni_ws_Raspi_v2/
│   ├── run_tests.sh
│   └── src/
│       ├── omni_bridge/{omni_bridge,config,launch,test}
│       ├── omni_interfaces/{msg,CMakeLists.txt,package.xml}
│       ├── omni_vision/{omni_vision,launch,test}
│       ├── omni_mission/{omni_mission,config,launch,test}
│       ├── omni_bringup/{launch,scripts,udev,config}
│       └── omni_description, omni_localization, omni_nav   # nav tidak dipakai misi v2
└── (baru) omni_ws_laptop/src/{omni_interfaces,omni_infer}  # inferensi ONNX
```

---

## 3. Perintah build & tes (jalankan dari root repo)

```bash
# Firmware
cd omni3x_ros/omni3x
pio run                       # build env omni3x
./host_test/run_host_tests.sh # tes host

# ROS Pi
cd omni_ws_Raspi_v2
colcon build --symlink-install
source install/setup.bash
./run_tests.sh                # tes tanpa ROS (pytest per paket)

# ROS laptop (workspace terpisah)
cd omni_ws_laptop
colcon build --symlink-install
source install/setup.bash
```

**Verifikasi wajib tiap perubahan:** build + tes yang relevan harus lulus sebelum melapor selesai.

---

## 4. Urutan kerja

| Fase | Kerjakan | Bukti selesai |
|---|---|---|
| **F1 Firmware** | `config.h`, `navigation.*`, `webui.cpp`, `main.cpp`, `host_test/` | `pio run` + host test lulus; `s` v2 terlihat |
| **F2 Bridge** | `protocol.py`, `bridge_node.py`, `bridge.yaml` | `ros2 topic echo /robot/status` memuat `nav_phase,wp_id,hold,arrival_seq` |
| **F3 Vision Pi** | `floor_seg_node.py` → `/vision/obstacles`; launch tanpa `box_detector` | RViz/`ros2 topic echo` menampilkan obstacle |
| **F4 Laptop** | package `omni_infer` | `/box/tracks` stabil pada kotak |
| **F5 Mission** | FSM `mission_node.py`, service `~/start`,`~/abort` | servo + grip + release bekerja |
| **F6 Integrasi** | `real_vision.launch.py`, uji lapangan | semua kriteria PRD §7 |

Jangan mengerjakan F2 sebelum F1 lulus tes host, karena bridge mengasumsikan `pv=2`.

---

## 5. Aturan protokol

- **`pv` = 2.** Naikkan hanya bila field/arti berubah. Bridge punya `pv_expected`.
- **Satu pesan = satu baris JSON** diakhiri `\n`. Jangan kirim JSON multi-baris.
- **Satuan:** cm, cm/s, deg/s untuk frame firmware; m, m/s, rad/s untuk ROS.
- **Frame:** firmware `+x` kanan, `+y` depan; ROS `+x` depan, `+y` kiri.
- **`obs` bersifat mengganti**, maksimum 8 titik, buang bila > 500 ms.
- **Heartbeat** diperbarui oleh setiap JSON valid; jangan mengandalkan `hb` saja.

Contoh cepat:

```bash
# mulai rute 0
echo '{"cmd":"route_go","r":0}' > /dev/omni_esp
# lihat status
python3 - <<'PY'
import serial, json
s = serial.Serial('/dev/omni_esp', 460800, timeout=2)
for _ in range(20):
    l = s.readline().decode(errors='ignore').strip()
    if '"s"' in l: print(json.dumps(json.loads(l)['s'], indent=1)); break
PY
```

---

## 6. Konvensi kode

- **Firmware C++:** C++17, gaya file sekitar (2 spasi, `#pragma once`, nama `camelCase`). Hindari alokasi dinamis di jalur kontrol.
- **Python ROS:** `rclpy`, parameter di YAML, tanpa angka ajaib di node. Ikuti pola `mission_core.py`/`align_core.py` yang sudah ada (logika murni dapat dites tanpa ROS).
- **Komentar:** minimal dan informatif, bahasa Indonesia seperti file sekitar. Jangan menambah komentar dekoratif.
- **Logging:** gunakan `diagnostics`/`get_logger()`; jangan `print()` di node.
- **Nama topik/service:** ikuti tabel `DESIGN.md` §5.

---

## 7. Invarian keselamatan (uji ini dulu)

1. E-stop → `mode=2`, kecepatan nol dalam ≤ 100 ms.
2. Heartbeat hilang 1000 ms → keluar hold/ROS, berhenti.
3. `vel` basi 200 ms → nol.
4. Hold tanpa aktivitas 8 s → `release` (rute lanjut), bukan diam selamanya.
5. Trip/override → misi `ABORT`, `arm` latch reset.
6. Gripper tidak diverifikasi → jangan `release` seolah sukses (kebijakan: abort atau skip sesuai `mission.yaml`).

---

## 8. Jangan dilakukan

- Menambah `ros2 launch nav2_bringup ...` atau `NavigateToPose` di alur misi v2.
- Mengubah `omni_nav/` untuk misi v2 (biarkan; tidak dipakai).
- Menyalin `build/install/log` dari workspace lain (mis. Jetson).
- Menyimpan model ONNX besar ke git; taruh di `models/` yang di-ignore dan dokumentasikan unduhannya.
- Mengubah `pv` di satu sisi saja.
- Memanggil `resume` dari kode otomatis.

---

## 9. Kriteria selesai (per fase)

**F1:** `pio run` sukses; `host_test` lulus; unit test hold (masuk, `vel` diterima, timeout, `release`) ada dan lulus; `s` memuat `wp/ph/h/ar`.

**F2:** `colcon build` sukses; `ros2 topic echo /robot/status` menampilkan field baru; service `~/start_route` dan `~/release_hold` ada; `obs` terkirim 10 Hz saat ada `/vision/obstacles`.

**F3:** `floor_seg` mempublikasikan `/vision/obstacles`; `vision.launch.py` tidak menjalankan `box_detector`; RAM stabil (`free -h`).

**F4:** `omni_infer` menerbitkan `/box/tracks`; pose masuk akal terhadap TF; model termuat dari path config.

**F5:** FSM berpindah `TRAVEL→FIND_BOX→ALIGN→GRIP→RELEASE→TRAVEL`; timeout memicu skip; E-stop memicu `ABORT`.

**F6:** seluruh PRD §7 lulus di lapangan; tidak ada `nav2_*` berjalan.

---

## 10. Serah-terima

Saat selesai, laporkan:

- fase yang dikerjakan dan perintah verifikasi beserta hasilnya;
- file yang berubah (path + ringkas);
- parameter yang diubah dan alasannya;
- sisa TODO lapangan (kalibrasi, model, toleransi);
- risiko yang ditemukan saat implementasi.
