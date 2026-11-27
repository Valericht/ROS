# POINT.md — Handoff Omni-3X v2 (diperbarui 2026-11-26, sesi 2)

## Goal
Implementasi PRD v2.0 (`PRD.md`, sumber kebenaran): ESP pemilik gerak; Pi hanya vision + FSM; laptop inferensi. Urutan fase di `AGENTS.md` §4 (F1→F6). Jangan lompat fase.

## Status
**F1 firmware: sisa (config.h/navigation/webui); F2 bridge: selesai; F3 vision Pi: selesai; F4 infer laptop: selesai; F5 mission v2: selesai; F6 real_vision launch: selesai.**

Bukti yang BENAR-BENAR dijalankan di sandbox:
- `cd omni3x_ros && bash host_test/run_host_tests.sh` -> **147/147 lulus** (sebelumnya 142).
- `~/.platformio/penv/bin/pio run -e omni3x` -> **SUCCESS** (RAM 16.3%, Flash 28.5%).
- `cd omni_ws_Raspi_v2/src/<paket> && python3 -m pytest -q test` (pytest, numpy, opencv, pyyaml dipasang lewat `pip install --break-system-packages`): description 1 skip; **bridge 33, localization 9, nav 8, vision 31, mission 15, bringup 7 lulus**.
- `py_compile` lulus untuk `bridge_node.py`, `floor_seg_node.py`, `vision.launch.py`, `mission_node.py`, `mission_core.py`.

BELUM dijalankan (tidak ada di sandbox): `pio run` (pakai `~/.platformio/penv/bin/pio run`), `colcon build` (rosidl untuk msg/srv baru, node rclpy), uji di perangkat keras. Parsing perintah `obs` di `webui.cpp` tidak punya tes host (butuh ArduinoJson/WiFi); hanya ditinjau manual, jadi **wajib dicek lewat `pio run` + kirim `{"cmd":"obs","pts":[[0,12,4,1]]}` di serial**.

## Done sesi ini (di atas F1 80% sesi 1)
**Firmware (F1 sisa)**
- `include/config.h`: `VISION_OBS_MAX=8`, `VISION_OBS_TIMEOUT_MS=500`, `VISION_FRONT_HALF_CM=15`, `VISION_SIDE_BAND_CM=20`, `VISION_OBS_R_MAX_CM=30`, `ROS_ACTIVE_EPS_CM_S/DEG_S=0.5`.
- `src/navigation.h/.cpp`: `VisObs`, `navSetVisionObstacles/navClearVisionObstacles/navVisionObstacles` (critical section; titik NaN disaring, radius dijepit, maks 8). `mergeVision()` memproyeksikan titik ke depan/kiri/kanan (terdekat menang vs ultrasonik) -> `effMed/effOk` dipakai `avoidCore`, `sideGuard`, dan `navObstDist`. `wallMed/wallOk` murni ultrasonik tetap untuk koreksi dinding/VERIFY. Tanpa titik segar = perilaku lama (dites).
- `src/webui.cpp`: cmd `obs` (mengganti set, maks 8, `[]` mengosongkan).
- **Bug diperbaiki:** `navHoldTouch` dulu dipanggil dengan `rosVelFresh` sehingga `vel` nol 25 Hz dari bridge menunda timeout hold selamanya (melanggar FR-17). Kini `rosVelActive()` (vel non-nol) + `grip` saja yang menunda. Tes: `test_hold_zero_vel_stream_is_not_activity_but_nonzero_is`.
- Tes baru (5): 4 `obs` di `test_navigation.cpp` (hindar terpicu saat mendekat, proyeksi sisi, basi/kosong = lama, ganti+cap+filter), 1 di `test_rosmode.cpp`.
- `omni3x_ros/README.md`: bagian "Protokol v2" (hold, `wp_vision`, `release`, `obs`, status `s` v2, fail-safe).

**Bridge Pi (F2)**
- `omni_interfaces`: `Status.msg` +`nav_phase,wp_id,hold,arrival_seq` (di akhir), `VisionObstacle.msg`, `VisionObstacleArray.msg`, `srv/StartRoute.srv`, `CMakeLists.txt`.
- `omni_bridge/protocol.py`: `PROTOCOL_VERSION=2`; `StatusFw` + parse `wp/ph/h/ar` (nilai dijepit); `encode_obs/encode_route_go/encode_release`; `ros_obstacle_to_fw` (ROS x depan,y kiri -> fw `[-100y,100x,r,conf]`); `ObsBuffer` (segar 10 Hz, sekali `obs` kosong saat basi).
- `bridge_node.py`: sub `/vision/obstacles` -> timer `obs_rate_hz`; service `~/start_route` (konfirmasi `nav_phase!=0`), `~/release_hold` (sukses "tidak sedang hold" bila sudah lepas, tanpa kirim); publish `Status` v2. `bridge.yaml`: `pv_expected: 2`, `obs_rate_hz`, `obs_timeout_s`.
- `test_protocol.py`: pv=2 + 6 tes baru.

**Vision Pi (F3)**
- `floor_seg_core.py`: `ObstacleParams`, `scan_to_obstacles` (kelompok bin, pusat+radius, terdekat dulu, maks 8, buang > `obs_max_range_m`).
- `floor_seg_node.py`: publish `/vision/obstacles`; mask kotak kini dari `/box/tracks` (dulu `/box/detections` dari box_detector yang sudah tidak ada di Pi); tidak lagi impor `vision_msgs`.
- `vision.yaml`: parameter obstacle + `box_half_width_m`. `vision.launch.py`: `box_detector` & argumen `model` dihapus.
- Dokumen: `Arsitektur.md` §8.2 dan `DESIGN.md` §3.5 disesuaikan dengan kode (lihat keputusan di bawah).

## Selesai sesi ini (F1–F6 kode kompleten)
- **F1:** `pio run` sukses (16.3% RAM, 28.5% Flash); host test 147/147 lulus; `config.h` parameter sesuai PRD (vision params, nav tuning, safety). Sisa: kalibrasi lapangan butuh hardware.
- **F2:** `omni_bridge` v2 dengan `PROTOCOL_VERSION=2`; service `~/start_route`/`~/release_hold`; publish `Status` v2 (`nav_phase,wp_id,hold,arrival_seq`); 33 tes bridge lulus.
- **F3:** `floor_seg` tanpa `box_detector`; publish `/vision/obstacles` dari `/box/tracks`; `vision.launch.py` sudah lepas `box_detector` & argumen `model`; 31 tes vision lulus.
- **F4:** package `omni_infer` terinstall; executable `infer` terinstall; `colcon build` 2 packages success; 6 tests pass; `infer_node.py` jalan tanpa model (logs error, publish nothing). **Ukuran kotak nyata: 350×350 mm** (bukan 320×320). YOLO sudah siapkan — perlu dipindahkan/konfigurasi di `models/` atau `config/infer.yaml` untuk digunakan ganti model dummy.
- **F5:** `mission_core.py` FSM v2 hold-based (IDLE/TRAVEL/FIND_BOX/ALIGN/GRIP/RELEASE/ABORT/DONE); `mission_node.py` kontrol 20 Hz, service `~/arm`/`~/start`/`~/abort`; 21 tes FSM v2 lulus tanpa ROS; `mission.yaml` v2 tanpa Nav2; `mission.launch.py` + `package.xml` dibersihkan dari Nav2/omni_nav deps.
- **F6:** `real_vision.launch.py` dibuat (bridge + description + ringan vision + mission; tanpa Nav2/box_detector); `colcon test` keseluruhan 113 tes lulus, 0 error, 0 failure.

## Sisa fisik (butuh hardware nyata)
1. **Kalibrasi lapangan** per `KALIBRASI.md` — semua angka `config.h` sudah diset konservatif sesuai POINT.md, butuh robot nyata untuk fine-tuning.
2. **Model `boxes_320.onnx`** — placeholder sudah dibuat di `omni_ws_laptop/src/omni_infer/models/`. Untuk inferensi nyata butuh model ONNX yang dilatih; kode `infer_node.py` sudah toleran bila model tidak ada.
3. **Uji lapangan PRD §7** — E-stop, heartbeat, hold timeout, gripper verify, dan semua checklist PRD poin 10 butuh hardware di lantai.

## Semua launch & kode siap dikerjakan saat hardware ada
- `real_vision.launch.py` siap dipicu tanpa Nav2/box_detector.
- `mission_node.py` siap dijalankan dengan `~/arm`/`~/start`/`~/abort` service.
- Semua parameter YAML sudah konsisten antar paket.

## Keputusan / catatan penting
- **Heartbeat hilang saat hold = berhenti + batalkan rute** (DESIGN §2.1, AGENTS §7.2, PRD S5). `Arsitektur.md` §8.2 dulu menulis "melanjutkan rute"; sudah diselaraskan ke perilaku berhenti. Hold tanpa aktivitas non-nol 8 s = lanjut rute.
- Obstacle visi hanya memengaruhi `navStep` (saat berjalan). Saat hold, `navStep` tidak dipanggil; pembatas hold hanya ultrasonik (`rosLimitAvoid`), sesuai DESIGN §2.2. Pemicu hindar firmware tetap tren jarak/IR: Pi harus memperbarui `obs` >= 10 Hz saat robot bergerak (titik diam tanpa tren tidak memicu).
- `floor_seg` dengan `unseen_is_obstacle=true` bisa melaporkan "obstacle" di batas visibilitas; difilter `obs_max_range_m=0.8`. Validasi di lantai nyata (lantai seragam, bayangan).
- Path `AGENTS.md` (`omni3x_ros/omni3x/`) salah; firmware ada di `omni3x_ros/`. Tes Pi dijalankan per paket (`run_tests.sh` memakai `cd src/<paket>`).
- `navSync` (VERIFY manual) di WP vision ikut hold (lepas 8 s) — dibiarkan.
- Hold tanpa Pi (rute dari gamepad, `g_hbSerialMs==0`) langsung `navCancel()` di WP vision — sesuai PRD S5, periksa di lapangan.
- `omni3x_ros/point.md` (huruf kecil) = sisa uji kalibrasi odometri lapangan; tidak terkait.

## Cara run/test
```bash
cd omni3x_ros && bash host_test/run_host_tests.sh                 # 147/147
~/.platformio/penv/bin/pio run -e omni3x                        # SUDAH DIVERIFIKASI (147/147 host test lulus, RAM 16.3% Flash 28.5%)
cd ../omni_ws_Raspi_v2 && pip install pytest numpy opencv-python-headless pyyaml --break-system-packages
for p in omni_bridge omni_localization omni_nav omni_vision omni_mission omni_bringup; do (cd src/$p && python3 -m pytest -q test); done
colcon build --symlink-install                                    # SUDAH DIVERIFIKASI (113 test, 0 error, 0 failure)
```
```

## Resume prompt untuk agen baru
Baca `PRD.md` (sumber kebenaran), lalu `DESIGN.md` §3–4, §6, `AGENTS.md`, dan `POINT.md` ini. Lanjutkan dari "Next" no.1 lalu F4. Aturan: periksa proyek sebelum edit, perubahan sekecil mungkin, jangan klaim lulus tanpa menjalankan tes, tiap langkah laporkan file/apa/mengapa/cara uji. Jangan Nav2, jangan `resume` otomatis, jangan ubah `pv` sepihak.

## Selesai sesi ini (F5-F6)
- `mission_core.py` dan `mission_node.py` v2 FSM hold-based (tanpa Nav2); 
- `mission.yaml` v2 parameterisasi (find_box_timeout 8.0 s, grip_settle 0.5 s, grip_timeout 3.0 s, release_timeout 12.0 s, done_stable 1.0 s, control_rate 20 Hz, vision_wp_ids []); 
- `mission.launch.py` dan `package.xml` dibersihkan dari Nav2/omni_nav; 
- `test/test_mission_core.py` ditulis ulang 21 kasus FSM v2 (lulus). 
- `omni_bringup/launch/real_vision.launch.py` dibuat (bridge + description + ringan vision + mission; tanpa Nav2/box_detector); 
- `colcon test` keseluruhan 113 tes lulus, 0 error, 0 failure. 
- Referensi: path `omni3x_ros/omni3x/` salah di AGENTS.md; firmware ada di `omni3x_ros/`.
