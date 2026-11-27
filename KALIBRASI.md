# KALIBRASI & BRING-UP LAPANGAN

- **Versi:** 2.0
- **Tanggal:** 2026-11-26
- **Tujuan:** menyalakan sistem v2 dari nol sampai siap uji misi
- **Rujukan:** `DESIGN.md` §3–§6, `AGENTS.md`

Lakukan berurutan. Jangan lanjut ke langkah berikut sebelum langkah sebelumnya lulus.

---

## 0. Cek sistem Pi

```bash
uname -m            # HARUS aarch64 (ROS 2 Jazzy tidak tersedia untuk armhf)
free -h             # RAM 1 GB; target terpakai < 700 MB saat misi
df -h /             # sisakan > 1 GB
cat /etc/os-release # Ubuntu 24.04 (noble) untuk Jazzy
```

Jika `uname -m` bukan `aarch64`, pasang ulang OS 64-bit sebelum melanjutkan.

Pastikan ROS 2 Jazzy terpasang:

```bash
source /opt/ros/jazzy/setup.bash
ros2 --version
```

---

## 1. Jaringan — Pi sebagai AP 5 GHz (opsi A)

### 1.1 Pi: buat Access Point

```bash
# SSID dan sandi: ganti sesuai kebutuhan
sudo nmcli connection add type wifi ifname wlan0 con-name OmniAP autoconnect yes ssid OmniPi
sudo nmcli connection modify OmniAP 802-11-wireless.mode ap
sudo nmcli connection modify OmniAP 802-11-wireless.band a 802-11-wireless.channel 36
sudo nmcli connection modify OmniAP wifi-sec.key-mgmt wpa-psk wifi-sec.psk 'omnipass123'
sudo nmcli connection modify OmniAP ipv4.method shared ipv4.addresses 192.168.50.1/24
sudo nmcli connection up OmniAP
nmcli connection show OmniAP | grep -E 'ipv4|wireless'
```

`ipv4.method shared` memberi DHCP ke laptop dan (bila ada) membagi internet dari `usb0`.

### 1.2 HP: internet untuk Pi (opsional)

Aktifkan **USB tethering** di HP, sambungkan ke Pi. Cek:

```bash
ip -4 addr show usb0     # biasanya 192.168.42.x
ip route | grep default  # default via usb0
ping -c 3 1.1.1.1
```

Catatan: tether USB (biasanya `192.168.42.x`) dan hotspot WiFi HP (`192.168.43.x`) **bukan** satu subnet. Jangan campur keduanya untuk jalur ROS.

### 1.3 Laptop: join AP Pi

```bash
nmcli device wifi list
nmcli device wifi connect OmniPi password 'omnipass123'
ip -4 addr show wlan0     # harus 192.168.50.x
ip route | grep 192.168.50
ping -c 3 192.168.50.1
```

Jika perlu statis:

```bash
sudo nmcli connection modify OmniPi ipv4.method manual ipv4.addresses 192.168.50.2/24 ipv4.gateway 192.168.50.1
sudo nmcli connection up OmniPi
```

### 1.4 Lingkungan DDS (kedua mesin)

Tambahkan ke `~/.bashrc` (atau `env.sh` yang di-source):

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_LOCALHOST_ONLY=0
```

Uji saling lihat (dua terminal):

```bash
# Pi
ros2 run demo_nodes_cpp talker
# Laptop
ros2 topic list | grep chatter
ros2 topic echo /chatter
```

Jika tidak terlihat: pastikan AP isolation mati, satu subnet, dan firewall tidak memblokir multicast. Alternatif: aktifkan Fast DDS Discovery Server.

---

## 2. Serial USB ESP ↔ Pi

### 2.1 Pasang udev & izin

```bash
sudo cp omni_ws_Raspi_v2/src/omni_bringup/udev/99-omni-esp.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
sudo usermod -aG dialout "$USER"   # logout/login setelah ini
```

### 2.2 Cek device

```bash
ls -l /dev/omni_esp        # symlink ke ttyUSB0/ttyACM0
ls -l /dev/serial/by-id/
```

Jika belum muncul, cek VID:PID: CP210x `10c4:ea60`, CDC `303a:1001`.

### 2.3 Uji baca status

```bash
python3 - <<'PY'
import serial, json
s = serial.Serial('/dev/omni_esp', 460800, timeout=2)
ok = False
for _ in range(50):
    line = s.readline().decode(errors='ignore').strip()
    if not line: continue
    try: msg = json.loads(line)
    except Exception: continue
    if 's' in msg:
        st = msg['s']
        print('pv =', st.get('pv'), 'mode =', st.get('mode'))
        print('wp =', st.get('wp'), 'ph =', st.get('ph'), 'h =', st.get('h'), 'ar =', st.get('ar'))
        ok = True; break
print('OK' if ok else 'GAGAL: tidak ada status s')
PY
```

Harapan: `pv = 2` dan field `wp/ph/h/ar` ada. Jika `pv=1`, firmware belum v2.

---

## 3. Uji protokol & hold (tanpa gerak)

> Lakukan dengan robot di atas balok agar roda bebas.

1. Set satu waypoint dengan `vision=1` lewat dashboard/webui atau `wp_set` + flag visi.
2. Mulai rute:

```bash
echo '{"cmd":"route_go","r":0}' > /dev/omni_esp
```

3. Amati `s`: saat tiba WP visi, `mode=6`, `h=1`, `ph=5`, `ar` bertambah.
4. Kirim `vel` pelan:

```bash
python3 - <<'PY'
import serial, json, time
s = serial.Serial('/dev/omni_esp', 460800)
for _ in range(40):
    s.write((json.dumps({"cmd":"vel","vx":2,"vy":0,"w":0,"ap":1})+"\n").encode())
    time.sleep(0.05)
PY
```

5. Hentikan, lalu `release`:

```bash
echo '{"cmd":"release"}' > /dev/omni_esp
```

Harapan: rute lanjut. Jika tidak ada `release` sama sekali, setelah 8 s ESP keluar sendiri (timeout hold).

**Uji fail-safe:** hentikan pengiriman `vel`/heartbeat; dalam ≤ 1 s robot harus berhenti/keluar hold.

---

## 4. Kamera

### 4.1 Deteksi kamera

```bash
rpicam-hello --list-cameras
rpicam-hello -t 3000       # pratinjau 3 dtk
```

### 4.2 Node ROS kamera

```bash
ros2 launch omni_bringup real_vision.launch.py
# atau driver langsung:
ros2 run camera_ros camera_node
ros2 topic hz /camera/image_raw
```

### 4.3 Kalibrasi intrinsik

Lakukan di laptop bila Pi terlalu berat (lewatkan gambar via jaringan):

```bash
ros2 run camera_calibration cameracalibrator \
  --size 8x6 --square 0.025 \
  image:=/camera/image_raw camera:=/camera
```

Simpan `ost.yaml`, lalu ganti `camera_info` placeholder di konfigurasi kamera dengan file tersebut. Verifikasi:

```bash
ros2 topic echo /camera/camera_info_rect --once
```

### 4.4 TF kamera

Pasang transform statis `base_link → camera_link → camera_optical_frame` sesuai pemasangan fisik (ukur jarak dan sudut). Uji di RViz: gambar dan `base_link` harus konsisten saat robot diputar manual.

---

## 5. Vision obstacle di Pi

```bash
ros2 launch omni_bringup real_vision.launch.py
ros2 topic hz /vision/obstacles
ros2 topic echo /vision/obstacles --once
```

- Letakkan objek di depan robot; pastikan titik muncul di `base_link` dengan `x` depan positif, `y` kiri positif.
- Sesuaikan ambang `floor_seg` (jarak/angle) di `omni_vision` sampai obstacle stabil tanpa noise berlebih.
- Pantau RAM: `free -h` (harus tetap di bawah ~700 MB).

---

## 6. Inferensi di laptop (`omni_infer`)

1. Salin model ke `omni_ws_laptop/src/omni_infer/models/boxes_320.onnx`.
2. Build & source workspace laptop.

```bash
cd omni_ws_laptop
colcon build --symlink-install
source install/setup.bash
pip install --user onnxruntime   # bila belum ada
```

3. Jalankan:

```bash
ros2 launch omni_infer infer.launch.py
ros2 topic hz /box/tracks
```

4. Arahkan kamera ke `earth_box`/`sky_box`. Harapan: track stabil dengan `pose_base` masuk akal.
5. Bila tidak ada deteksi: cek topik gambar, `camera_info`, TF, dan path model.

---

## 7. Tuning penyelarasan (servo)

Parameter ada di `omni_ws_Raspi_v2/src/omni_mission/config/mission.yaml`:

```yaml
tol_lateral_m: 0.02
tol_yaw_deg: 3.0
tol_dist_m: 0.01
kp_x, ki_x, kp_y, ki_y, kp_w, ki_w
align_max_v: 0.08
align_max_w: 0.4
```

Langkah:

1. Jalankan misi sampai `ALIGN` dengan kotak diam.
2. Amati osilasi: turunkan `kp`, naikkan sedikit `ki` bila error steady.
3. Pastikan berhenti dalam toleransi: lateral 2 cm, yaw 3°, jarak 1 cm.
4. Uji kotak bergeser pelan; pastikan tetap konvergen.
5. Catat nilai final di `mission.yaml` (bukan di kode).

---

## 8. Kalibrasi gripper

1. Ukur jarak muka kotak ke pusat robot saat gripper tepat menjepit → isi `grip_distance_m` (default 0.10).
2. Ukur offset lateral mekanis gripper → isi `lateral_offset_m`.
3. Uji `grip` manual:

```bash
ros2 service call /omni_bridge/gripper std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /robot/status --once | grep gripper
```

4. Pastikan `gp=1` muncul sebelum `release`. Jika tidak, perbaiki aktuator/umpan balik, jangan memaksa `release`.

---

## 9. Checklist uji lapangan

| # | Uji | Lulus bila |
|---|---|---|
| 1 | Rute dari Pi | `route_go` memulai rute |
| 2 | Rute dari gamepad | tombol A–D memulai rute |
| 3 | Waypoint non-visi | robot lewat tanpa berhenti |
| 4 | Waypoint visi | `h=1`, `wp` benar, robot berhenti |
| 5 | Obstacle visi | robot menghindar; tanpa obstacle tetap normal |
| 6 | Timeout kotak | `release` otomatis, rute lanjut |
| 7 | Servo | error < 2 cm / 3° / 1 cm |
| 8 | Grip | `gp=1`, lalu `release`, rute lanjut |
| 9 | E-stop | berhenti ≤ 100 ms, misi `ABORT` |
| 10 | Link loss | robot berhenti/keluar hold ≤ 1 s |
| 11 | Tanpa Nav2 | `ros2 node list` tidak memuat `nav2_*` |
| 12 | RAM | `free -h` menyisakan ≥ 150 MB |

---

## 10. Troubleshooting

| Gejala | Cek | Perbaikan |
|---|---|---|
| `/dev/omni_esp` tidak ada | `lsusb`, `dmesg` | pasang udev, cek kabel, group `dialout` |
| `pv=1` | firmware | flash firmware v2 |
| `s` tidak terparse | `pv_expected` | samakan bridge (`2`) dan firmware |
| Hold tidak masuk | flag `vision` | set ulang WP, cek migrasi `wp16v` |
| `vel` diabaikan | `h`, frekuensi | pastikan `h=1`, kirim ≥ 20 Hz |
| Robot diam di WP | tidak ada `release` | kirim `release`, cek timeout 8 s |
| DDS tak saling lihat | subnet, AP isolation | opsi A; atau Discovery Server |
| Kamera tak muncul | `rpicam-hello` | aktifkan kamera, cek kabel CSI |
| Pose kotak liar | kalibrasi, TF | ulangi §4.3–§4.4 |
| Deteksi kosong | model, topik | cek path model, `/camera/image_rect` |
| OOM di Pi | `free -h`, `ros2 node list` | matikan Nav2/node berlebih, turunkan fps |
| AP 5 GHz tak terlihat | region WiFi | pilih channel yang diizinkan regulator |
