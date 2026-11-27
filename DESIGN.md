# DESIGN — Detail Teknis Implementasi v2

- **Versi:** 2.0
- **Tanggal:** 2026-11-26
- **Dokumen induk:** `Arsitektur.md`
- **Untuk:** agen AI implementator (lihat juga `AGENTS.md`)

Dokumen ini adalah spesifikasi teknis yang cukup rinci untuk implementasi tanpa menebak. Semua path relatif terhadap `Documents/Omni/OmniROS/`.

---

## 1. Prinsip desain

1. **Satu pemilik gerak.** Hanya ESP yang menghasilkan gerak akhir. Pi memberi `vel` hanya saat `HOLD_VISION`.
2. **Protokol ber-versi.** Perubahan format wajib menaikkan `pv`. Bridge menolak data bila `pv` tak cocok.
3. **Fail-safe default.** Timeout selalu berarti "berhenti" atau "lewati", tidak pernah "terus tanpa batas".
4. **Frame eksplisit.** Semua pertukaran posisi menyebut frame dan satuan.
5. **Tanpa Nav2.** Pi tidak menjalankan `nav2_*`.
6. **Bisa diuji tanpa hardware.** Firmware punya `host_test/`; ROS punya `run_tests.sh`.

---

## 2. State machine detail

### 2.1 ESP — mode & phase

Mode global (`Telemetry.mode`, `include/config.h:303`):

| Nilai | Nama | Kapan |
|---|---|---|
| 0 | MANUAL | idle manual |
| 1 | AUTO | preset/rute berjalan |
| 2 | STOP | trip/estop/failsafe |
| 3 | TES GERAK | motion test |
| 4 | JALAN DASHBOARD | jog |
| 5 | ROS | `ros on` (debug/manual) |
| **6** | **HOLD_VISION** | **baru**: berhenti di WP visi, menerima `vel` |

Phase navigasi (`src/navigation.cpp`), tambah `PH_HOLD_VISION = 5`:

| Nilai | Nama |
|---|---|
| 0 | PH_NONE |
| 1 | PH_MOVING |
| 2 | PH_ROTATING |
| 3 | PH_VERIFY |
| 4 | PH_GRIP |
| **5** | **PH_HOLD_VISION** |

Transisi hold:

```
MOVING/ROTATING/VERIFY selesai
  └─ if (waypoint.vision && !wp.served)
        phase = PH_HOLD_VISION
        holdWpId = current id
        ++arrSeq
        zero motion
        return true            // jangan completeWp()
  └─ else completeWp()

PH_HOLD_VISION
  ├─ (request release)  -> wp.served = true; completeWp()
  ├─ (idle > HOLD_IDLE_TIMEOUT_MS) -> release implisit
  └─ (estop/trip/pad/hb lost) -> navCancel()
```

`wp.served` adalah flag runtime (bukan disimpan ke NVS), direset saat `begin()`.

### 2.2 ESP — dispatch di `main.cpp`

Sisipkan cabang hold **sebelum** `rosOn` dan `navActive()`:

```
if (tripped || estop)              mode = 2
else if (navHoldActive()) {        mode = 6
    RosCmd rc = rosCommand(nowMs, dt, full, wm, wo);  // gated: butuh hb + vel fresh
    vx = rc.vx; vy = rc.vy; wz = rc.w; rosAv = rc.av;
    navTickHold(nowMs);            // timeout hold + release request
}
else if (rosOn) {                  mode = 5; ... }
else if (navJog()) {               mode = 4; ... }
else if (navActive()) {            mode = 1; navStep(...); }
else                              mode = 0; ...
```

Catatan: `navStep()` **tidak** dipanggil saat hold. Pembatas ultrasonik tetap aktif lewat `rosCommand`/`rosLimitAvoid`.

### 2.3 Pi — mission FSM

| State | Masuk bila | Aksi | Keluar |
|---|---|---|---|
| `IDLE` | start | menunggu arm + start | `TRAVEL` |
| `TRAVEL` | rute berjalan | pantau `Status` | `hold && wp_id∈vision_wps` → `FIND_BOX`; `mode==0` stabil 1 s → `DONE` |
| `FIND_BOX` | hold | kumpulkan `/box/tracks` stabil | track valid → `ALIGN`; timeout → `RELEASE(skip)` |
| `ALIGN` | track | `ap=1`, mask kotak, PI servo 20 Hz → `/cmd_vel` | konvergen → `GRIP`; lost/timeout → `FIND_BOX` |
| `GRIP` | konvergen | `grip=true`, tunggu `gp==1` | sukses → `RELEASE`; gagal → `ABORT` |
| `RELEASE` | grip ok/skip | `grip` biarkan, `ap=0`, unmask, `release_hold` | `TRAVEL` |
| `ABORT` | error | `stop`, `ap=0`, unmask | `IDLE` (butuh re-arm) |
| `DONE` | rute selesai | bersihkan | `IDLE` |

---

## 3. Protokol serial v2

### 3.1 Transport & framing

- UART/USB serial, **460800 baud**, 8N1.
- Satu pesan = satu baris JSON diakhiri `\n`.
- Semua angka panjang dalam cm / cm·s⁻¹ / deg·s⁻¹ (lihat tabel).
- Heartbeat: **setiap JSON valid** yang diterima memperbarui `g_hbSerialMs`; `{"cmd":"hb"}` sah.

### 3.2 Command (Pi → ESP)

| `cmd` | Parameter | Contoh | Keterangan |
|---|---|---|---|
| `route_go` | `r` (0..3) | `{"cmd":"route_go","r":0}` | mulai rute A–D |
| `release` | — | `{"cmd":"release"}` | keluar `HOLD_VISION`, lanjut |
| `obs` | `pts` array `[x,y,r,conf]` | `{"cmd":"obs","pts":[[10,35,8,0.9]]}` | ganti set obstacle (maks 8) |
| `vel` | `vx,vy,w,ap` | `{"cmd":"vel","vx":5,"vy":0,"w":0,"ap":1}` | hanya berlaku saat hold/ROS |
| `grip` | `on` (bool) | `{"cmd":"grip","on":true}` | solenoid |
| `stop` | — | `{"cmd":"stop"}` | batal/berhenti |
| `resume` | — | `{"cmd":"resume"}` | **manual saja** |
| `odom_reset` | — | `{"cmd":"odom_reset"}` | nol posisi & heading |
| `ros` | `on` (bool) | `{"cmd":"ros","on":false}` | debug; bukan jalur normal |
| `hb` | — | `{"cmd":"hb"}` | heartbeat eksplisit |
| *(tetap)* | `goto,wp_set,wp_here,wp_sync,wp_del,ramp_mark,preset,route_set,jog,stop_save,speed,safety,mtest,autotune,pid,tlm` | — | fungsi dashboard yang sudah ada dipertahankan |

**Aturan `obs`:**
- `x,y`: body-frame firmware, **cm** (`+x` kanan, `+y` depan).
- `r`: radius obstacle, cm.
- `conf`: 0..1 opsional (untuk log).
- Setiap pesan **mengganti** set sebelumnya. Kosongkan dengan `{"cmd":"obs","pts":[]}`.
- ESP membuang set bila lebih tua dari `VISION_OBS_TIMEOUT_MS` (500 ms).

### 3.3 Status (ESP → Pi) — `s` versi 2

```json
{"s":{"pv":2,"q":123,"ms":45678,"mode":1,"ros":0,"arm":0,"sf":0,"pl":0,
      "wp":3,"ph":5,"h":1,"ar":4,
      "us":[120.0,45.0,47.0],"uv":[1,1,1],"ir":0,"av":1.00,"et":0.98,
      "bat":-1.0,"gp":0,"pad":1,"ofl":0,"deny":[0,0]}}
```

| Field | Tipe | Sumber | Arti |
|---|---|---|---|
| `pv` | int | `ROS_PROTO_VER` | versi protokol = 2 |
| `q` | uint32 | counter task | nomor pesan |
| `ms` | uint32 | `millis()` | waktu ESP |
| `mode` | uint8 | `Telemetry.mode` | mode global (lihat 2.1) |
| `ros` | 0/1 | `rosOn` | mode ROS aktif |
| `arm` | 0/1 | `Telemetry.armed` | saat ini selalu 0 (dipertahankan) |
| `sf` | uint8 | `tripReason` | alasan safety |
| `pl` | 0/1 | `poseLost` | pose hilang |
| **`wp`** | **uint8** | **`navTargetId()`** | **id waypoint aktif (0 = tidak ada)** |
| **`ph`** | **uint8** | **`navPhase()`** | **0..5 (5 = hold vision)** |
| **`h`** | **0/1** | **`navHoldActive()`** | **1 = menerima `vel`** |
| **`ar`** | **uint32** | **`navArrSeq()`** | **naik tiap tiba WP vision** |
| `us` | float[3] | `usMed` | depan,kiri,kanan cm (-1 invalid) |
| `uv` | int[3] | `usOk` | validitas |
| `ir` | bitmask | `irBits()` | bit0 depan, bit1 kiri, bit2 kanan |
| `av` | float | `rc.av` | faktor batas kecepatan |
| `et` | float | `encTrust` | kepercayaan encoder |
| `bat` | float | `batt` | volt, -1 jika tak ada |
| `gp` | 0/1 | `gripperOn()` | status gripper |
| `pad` | 0/1 | `padConnected` | gamepad |
| `ofl` | uint32 | `rosDropped()` | odom drop |
| `deny` | [uint8,uint32] | `deny,denySeq` | kode penolakan |

> Field `wp, ph, h, ar` **ditambahkan**; field lama tidak berubah urutan/nama.

### 3.4 Konvensi frame & konversi

- **Firmware body:** `x` = kanan, `y` = depan, cm, yaw derajat.
- **ROS `base_link`:** `x` = depan, `y` = kiri, m, yaw rad.

```
fw→ros:  x_ros =  y_fw / 100      y_ros = -x_fw / 100
ros→fw:  x_fw  = -y_ros * 100     y_fw  =  x_ros * 100
vel ros→fw (sudah ada): vx_fw = -vy_ros*100 ; vy_fw = vx_ros*100 ; w_fw = deg(w_ros)
```

Untuk obstacle: Pi mengubah `VisionObstacle(x_fwd_m, y_left_m)` → `[x_fw=-100*y, y_fw=100*x, r_cm, conf]`.

### 3.5 Watchdog

| Timer | Nilai | Efek |
|---|---|---|
| `ROS_CMD_TIMEOUT_MS` | 200 | `vel` basi → kecepatan 0 |
| `ROS_HB_TIMEOUT_MS` | 1000 | heartbeat hilang → keluar hold/ROS, berhenti |
| `HOLD_IDLE_TIMEOUT_MS` | 8000 | tidak ada `vel` non-nol atau `grip` → `release` (vel nol dari bridge 25 Hz bukan aktivitas) |
| `VISION_OBS_TIMEOUT_MS` | 500 | set obstacle dibuang |

---

## 4. Data model firmware

### 4.1 `Waypoint`

```cpp
// src/navigation.h
struct Waypoint {
  bool  valid;
  float x, y;          // cm
  float yaw;           // deg
  bool  hasYaw;
  float wallL, wallR, wallF;
  bool  vision;        // BARU: hentikan & serahkan ke Pi
};
```

### 4.2 Penyimpanan NVS & migrasi

- Key baru: `nav/wp16v` (menyimpan struct dengan `vision`).
- Urutan baca saat `navBegin()`:
  1. `wp16v` (baru, lengkap)
  2. `wp16f` (lama) → salin field, set `vision=false`, lalu simpan `wp16v`
  3. `wp16z`/`wp16y`/`wp16`/`wp` (legacy) → migrasi seperti kode lama
- `routeCopyAll`/`routeSet` tidak berubah (`nav/rt`).

### 4.3 API navigasi baru

| Fungsi | Tujuan |
|---|---|
| `bool navHoldActive()` | true bila `phase==PH_HOLD_VISION` |
| `uint8_t navHoldWp()` | id WP yang sedang di-hold |
| `uint32_t navArrSeq()` | counter tiba WP vision |
| `void navRelease()` | minta `release` (thread-safe via `NavReq`) |
| `void navSetVisionObstacles(const VisObs* p, int n, uint32_t nowMs)` | set obstacle visi + cap waktu |
| `void navClearVisionObstacles()` | kosongkan |
| `bool navVisionObstacles(const VisObs*& p, int& n)` | akses untuk `navStep` |

`NavReq` ditambah field `bool release;`.

### 4.4 Integrasi obstacle visi ke `navStep`

- Simpan hingga `VISION_OBS_MAX = 8` titik `{x,y,r,ms}` dalam buffer yang dilindungi kritis singkat (dipakai task kontrol).
- Di awal `navStep()`, jika ada titik segar (<500 ms), proyeksikan ke tiga komponen seperti ultrasonik:
  - depan: `y_fw - r`, kiri, kanan berdasarkan `x_fw`.
  - Gunakan sebagai tambahan input `avoidObstacles()`/`applyAvoid()` dan `sideGuard()`.
- Titik visi bersifat **advisory**: tidak pernah lebih tinggi prioritas daripada trip/estop.
- Jangan mengubah perilaku saat tidak ada titik visi.

---

## 5. Antarmuka ROS 2

### 5.1 `omni_interfaces/msg/Status.msg` (diperluas)

Tambahkan di akhir (jangan ubah urutan field lama):

```text
uint8  nav_phase      # 0..5
uint8  wp_id          # 0 = tidak ada
bool   hold           # true = menerima vel
uint32 arrival_seq    # naik tiap tiba WP vision
```

Field lama tetap:
```text
std_msgs/Header header
bool link_ok
bool pv_ok
uint8 pv
bool ros_mode
bool safety_trip
string safety_reason
bool gripper
uint8 deny
string deny_text
float32 encoder_trust
bool slip
bool pose_degraded
bool pose_valid
bool pose_jump
uint32 overflow
```

### 5.2 Pesan baru

`omni_interfaces/msg/VisionObstacle.msg`
```text
float32 x          # base_link, meter, depan positif
float32 y          # base_link, meter, kiri positif
float32 radius     # meter
float32 confidence # 0..1
```

`omni_interfaces/msg/VisionObstacleArray.msg`
```text
std_msgs/Header header
omni_interfaces/VisionObstacle[] obstacles
```

`omni_interfaces/srv/StartRoute.srv`
```text
uint8 route        # 0..3
---
bool success
string message
```

### 5.3 Topik

| Topik | Tipe | Publisher | Subscriber |
|---|---|---|---|
| `/camera/image_rect` | `sensor_msgs/Image` | Pi (rectifier) | laptop |
| `/camera/camera_info_rect` | `sensor_msgs/CameraInfo` | Pi | laptop |
| `/vision/obstacles` | `VisionObstacleArray` | Pi (floor_seg) | bridge |
| `/vision/scan` | `sensor_msgs/LaserScan` | Pi | RViz (opsional) |
| `/box/tracks` | `BoxTrackArray` | laptop (`omni_infer`) | mission, RViz |
| `/robot/status` | `Status` | bridge | mission, laptop |
| `/odom_raw` | `nav_msgs/Odometry` | bridge | RViz |
| `/imu/data` | `sensor_msgs/Imu` | bridge | RViz |
| `/range/front|left|right` | `sensor_msgs/Range` | bridge | RViz |
| `/cmd_vel` | `geometry_msgs/Twist` | mission | bridge |
| `/estop` | `std_msgs/Empty` | mission/operator | bridge |

### 5.4 Service bridge

| Service | Tipe | Aksi ke ESP |
|---|---|---|
| `~/ros_mode` | `std_srvs/SetBool` | `{"cmd":"ros","on":...}` (debug) |
| `~/gripper` | `std_srvs/SetBool` | `{"cmd":"grip","on":...}` |
| `~/set_approach` | `std_srvs/SetBool` | set `ap` pada `vel` |
| `~/start_route` | `omni_interfaces/srv/StartRoute` | `{"cmd":"route_go","r":...}` |
| `~/release_hold` | `std_srvs/Trigger` | `{"cmd":"release"}` |
| `~/resume` | `std_srvs/Trigger` | `{"cmd":"resume"}` |
| `~/odom_reset` | `std_srvs/Trigger` | `{"cmd":"odom_reset"}` |
| `~/stop` | `std_srvs/Trigger` | `{"cmd":"stop"}` |

---

## 6. Perilaku node

### 6.1 `omni_bridge`

- `protocol.py`: `PROTOCOL_VERSION = 2`, parse field baru, `encode_obs(points_fw)`, `encode_route_go`, `encode_release`.
- `bridge_node.py`:
  - param `pv_expected: 2`.
  - subscriber `/vision/obstacles` → konversi ke cm/frame firmware → simpan; timer 10 Hz kirim `obs`.
  - service `start_route`, `release_hold`.
  - publikasikan `Status` dengan field baru.
  - perilaku lama (`vel` gate, `hb` 10 Hz, `estop`, `odom`, `range`, `imu`, diagnostics) dipertahankan.
- Saat `hold` menjadi true dan `vel` belum ada, biarkan gate mengirim nol (jangan kirim gerak).

### 6.2 `omni_mission`

- Tanpa `ActionClient(NavigateToPose)`, tanpa `nav2`.
- Sub: `/robot/status`, `/box/tracks`, `/estop`.
- Pub: `/cmd_vel`.
- Klien: `/omni_bridge/gripper`, `/omni_bridge/set_approach`, `/floor_seg/mask_boxes`, `/omni_bridge/release_hold`, `/omni_bridge/start_route`.
- Service: `~/arm` (SetBool), `~/start` (StartRoute), `~/abort` (Trigger).
- Servo: reuse `align_core.py`; publikasi `Twist` 20 Hz; set `ap=1`; mask kotak.
- Target selection: dari `/box/tracks`, pilih track stabil dengan kelas `earth_box`/`sky_box`, prioritas `stable_frames` lalu jarak `pose_base` terkecil.
- Release: setelah `gp==1` atau timeout → panggil `release_hold`; `ap=0`; `mask=false`.
- Safety: `~/arm` latch; trip/estop → `stop`, `ABORT`.

### 6.3 `omni_vision` di Pi

- `floor_seg_node.py`: selain `/vision/scan`, hitung titik obstacle dari bin yang valid dan publikasikan `/vision/obstacles` (base_link). Gunakan parameter jarak/angle yang ada.
- `vision.launch.py`: **jangan** jalankan `box_detector` di Pi. Tambahkan republish compressed bila tersedia.
- `image_rectifier_node.py`: tetap.

### 6.4 `omni_infer` di laptop (baru)

- Sub: `/camera/image_rect` (compressed bila ada) + `/camera/camera_info_rect`.
- TF: `base_link` ← frame kamera (statis, dari Pi).
- ONNX Runtime (`onnxruntime` pip), model `boxes_320.onnx`.
- Postprocess & pose: pakai ulang `omni_vision/omni_vision/box_core.py` (instal `omni_vision` di laptop) atau port minimal.
- Pub: `/box/tracks` (`BoxTrackArray`) dengan `pose_base` dan `pose_map` bila TF map tersedia.
- Parameter: `box_size_cm`, `grip_distance_m`, `lateral_offset_m`, ambang confidence, `stable_frames`.

---

## 7. Sequence (tekstual)

### 7.1 Pick normal
```
mission: arm=true -> start_route(0)
bridge -> ESP: {"cmd":"route_go","r":0}
ESP: mode=1 ... tiba WP3 (vision) -> phase=5, h=1, wp=3, ar++
bridge -> /robot/status (hold=true, wp=3)
mission: TRAVEL -> FIND_BOX
laptop -> /box/tracks (stable, earth_box)
mission: ALIGN (ap=1, mask=true) -> /cmd_vel
bridge -> ESP: {"cmd":"vel",...,"ap":1}
mission: konvergen -> gripper(true)
bridge -> ESP: {"cmd":"grip","on":true}
ESP -> s{gp=1}
mission: RELEASE -> release_hold, ap=0, mask=false
bridge -> ESP: {"cmd":"release"}
ESP: completeWp() -> lanjut
```

### 7.2 Timeout
```
mission: FIND_BOX 8 s tanpa track -> RELEASE(skip)
mission -> release_hold -> ESP lanjut
```

### 7.3 E-stop
```
estop/trip -> bridge: {"cmd":"stop"}; mission: ABORT; arm latch reset
```

---

## 8. Daftar file yang harus diubah / dibuat

### 8.1 Firmware — `omni3x_ros/omni3x/`

| File | Perubahan |
|---|---|
| `include/config.h` | `ROS_PROTO_VER=2`, `PH_HOLD_VISION`, `VISION_OBS_MAX`, `VISION_OBS_TIMEOUT_MS`, `HOLD_IDLE_TIMEOUT_MS` |
| `src/navigation.h` | `Waypoint.vision`; `NavReq.release`; tipe `VisObs`; deklarasi API baru |
| `src/navigation.cpp` | migrasi `wp16v`; simpan/muat `vision`; `navHoldActive/navRelease/navArrSeq`; `PH_HOLD_VISION` di `afterArrive/completeWp`; merge obstacle visi di `navStep`; timeout hold |
| `src/rosmode.h/.cpp` | akses `rosCommand` saat hold; jangan ubah watchdog |
| `src/main.cpp` | cabang dispatch `HOLD_VISION`; set `Telemetry` field baru; `navSetRosMode` tidak mengganggu hold |
| `src/webui.cpp` | handle `route_go`, `release`, `obs`; encoder `s` v2 (`wp,ph,h,ar`) |
| `host_test/` | tes: hold masuk/keluar, timeout, obs stale, status v2 |
| `README.md` | dokumentasi protokol v2 + hold |

### 8.2 ROS Pi — `omni_ws_Raspi_v2/src/`

| File | Perubahan |
|---|---|
| `omni_bridge/omni_bridge/protocol.py` | `PROTOCOL_VERSION=2`; parse `wp/ph/h/ar`; `encode_obs/encode_route_go/encode_release` |
| `omni_bridge/omni_bridge/bridge_node.py` | param `pv_expected=2`; service baru; subscriber `/vision/obstacles`; timer `obs` 10 Hz; publish `Status` v2 |
| `omni_bridge/config/bridge.yaml` | `pv_expected: 2`; tambah `obs_rate_hz: 10.0` |
| `omni_interfaces/msg/Status.msg` | tambah 4 field |
| `omni_interfaces/msg/VisionObstacle.msg` | **baru** |
| `omni_interfaces/msg/VisionObstacleArray.msg` | **baru** |
| `omni_interfaces/srv/StartRoute.srv` | **baru** |
| `omni_interfaces/CMakeLists.txt`, `package.xml` | daftarkan msg/srv baru (rosidl, dependensi `std_msgs`) |
| `omni_vision/omni_vision/floor_seg_node.py` | publish `/vision/obstacles` |
| `omni_vision/launch/vision.launch.py` | jangan jalankan `box_detector` di Pi |
| `omni_mission/omni_mission/mission_node.py` | FSM baru tanpa Nav2; service `~/start`, `~/abort`; servo & grip/release |
| `omni_mission/config/mission.yaml` | `find_box_timeout_s`, `vision_wp_ids` kosong (dari status), toleransi |
| `omni_bringup/launch/real_vision.launch.py` | **baru**; bridge + description + vision ringan + mission; tanpa Nav2/box_detector |
| `omni_bringup/scripts/setup_pi.sh` | tidak wajib ubah; pastikan `ros-jazzy-image-transport*` bila dipakai |

### 8.3 Laptop — workspace baru `omni_ws_laptop/src/`

| File | Perubahan |
|---|---|
| `omni_interfaces/` | salin dari workspace Pi (tipe pesan sama) |
| `omni_infer/` | **baru**: package Python, node `infer_node`, model ONNX, launch |
| `omni_infer/omni_infer/infer_node.py` | ORT, image+info, TF, publish `/box/tracks` |
| `omni_infer/config/infer.yaml` | ambang, ukuran kotak, model path |
| `rviz/omni.rviz` | konfigurasi tampilan |

---

## 9. Parameter default

| Parameter | Nilai | Lokasi |
|---|---|---|
| `SERIAL_BAUD` | 460800 | `config.h` |
| `ROS_PROTO_VER` | 2 | `config.h` |
| `ROS_ODOM_HZ` | 50 | `config.h` |
| `ROS_STATUS_HZ` | 10 | `config.h` |
| `ROS_CMD_TIMEOUT_MS` | 200 | `config.h` |
| `ROS_HB_TIMEOUT_MS` | 1000 | `config.h` |
| `HOLD_IDLE_TIMEOUT_MS` | 8000 | `config.h` |
| `VISION_OBS_TIMEOUT_MS` | 500 | `config.h` |
| `VISION_OBS_MAX` | 8 | `config.h` |
| `obs_rate_hz` | 10 | `bridge.yaml` |
| `find_box_timeout_s` | 8.0 | `mission.yaml` |
| gambar | 320×240 @ 10–15 fps | launch |
| `ROS_DOMAIN_ID` | 0 | env |

---

## 10. Mode kegagalan & pemulihan

| Gejala | Penyebab | Tindakan |
|---|---|---|
| `s` tidak terparse | `pv` beda | samakan firmware & `pv_expected`; cek `pv_ok` |
| Hold tidak masuk | `vision` flag tidak tersimpan | cek migrasi NVS & `route_set` |
| `vel` diabaikan | tidak dalam hold / `vel` basi | cek `h=1`, kirim ≥20 Hz |
| Robot diam di WP | tidak ada `release` | cek timeout hold 8 s; kirim `release` |
| Pose kotak liar | kalibrasi / TF | ulangi `KALIBRASI.md` |
| DDS tak saling lihat | beda subnet / AP isolation | pakai opsi A; atau Discovery Server |
| OOM di Pi | terlalu banyak node | pastikan Nav2 mati; turunkan fps |

---

## 11. Kompatibilitas & versi protokol

- Firmware & bridge **harus** sama-sama `pv=2`.
- Bridge lama (`pv_expected=1`) menolak `o`/`vel` dari firmware v2 — ini disengaja.
- Field baru hanya **ditambahkan**; field lama tidak diubah nama/urutan.
- Untuk debug, `ros on` tetap ada tetapi bukan jalur misi normal.
- Firmware v2 tetap menerima `preset`/`goto`/`route_go` dari dashboard/gamepad.

---

## 12. Strategi pengujian

1. **Host test firmware** (`host_test/run_host_tests.sh`): hold masuk/keluar, timeout, `obs` stale, encoder `s` v2.
2. **Unit test protokol** (`omni_bridge/test`): encode/decode v2, `obs`, koordinat.
3. **Tanpa ROS** (`./run_tests.sh`): logika `mission_core`, `align_core`, `floor_seg_core`, `box_core`.
4. **Integrasi bertahap**:
   - bridge saja → `ros2 topic hz /odom_raw` ≈ 50
   - hold palsu (publish status) → mission masuk `FIND_BOX`
   - track sintetis → servo menggerakkan `/cmd_vel`
   - `grip`/`release` → status berubah
5. **Lapangan**: `KALIBRASI.md`.
