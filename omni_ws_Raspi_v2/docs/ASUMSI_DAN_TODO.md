# Asumsi protokol dan data lapangan yang masih dibutuhkan

## A. Asumsi kontrak ESP32 <-> Pi (`docs/prd-esp-ros.md` tidak ada di paket yang diterima)
Sumber: DESIGN.md §5 + ARCHITECTURE. Semua terpusat di `omni_bridge/protocol.py` dan dapat ditimpa lewat parameter
`flag_bits_json`, `status_keys_json`, `deny_text_json` (bridge.yaml) tanpa mengubah kode.

| Hal | Asumsi | Parameter penimpa |
|---|---|---|
| `o` = `[seq,ms,x,y,yaw,vx,vy,w,gz,fl]` | x,y cm; yaw deg; vx,vy cm/s **badan**; w,gz deg/s | (kode) |
| Frame firmware -> ROS | x_ros=y_fw/100, y_ros=-x_fw/100, yaw_ros=yaw_sign*yaw_fw | `yaw_sign` |
| Bit `fl` | **Terverifikasi vs firmware (rosmode.h):** slip=0, stuck=1, degraded=2, pose_jump=3, reset=4, terrain bukan-FLAT=5, imu_ok=6 | `flag_bits_json` |
| `s` kunci | **Terverifikasi vs firmware (rosFormatStatus):** `pv,q,ms,mode,ros,arm,sf,pl,us,uv,ir,av,et,bat,gp,pad,ofl,deny:[kode,seq]`. `sfr` tidak dikirim firmware. | `status_keys_json` |
| `et` | 0..1 atau 0..100 (otomatis dinormalisasi) | - |
| Perintah | `{"cmd":"vel","vx","vy","w","ap"}` (vx kanan+, vy depan+, w kiri+), `ros{on}`, `grip{on}`, `hb`, `stop`, `resume`, `odom_reset` | - |
| `/estop` | tipe `std_msgs/Empty` -> kirim `stop` | - |
| `pv` diharapkan | 1 | `pv_expected` |

Bridge **menolak** `o`/`vel` sampai `s` dengan `pv` cocok diterima.

## B. Deviasi dari DESIGN.md §6
- Ditambah topik `/box/tracks` (`omni_interfaces/BoxTrackArray`): `/box/poses` (PoseStamped) tidak memuat kelas/ID, padahal misi perlu tahu Earth vs Sky.
  `/box/poses` tetap diterbitkan (kotak stabil terdekat).
- Ditambah `/camera/image_rect` + `/camera/camera_info_rect` (rektifikasi satu kali untuk apriltag, floor_seg, box_detector).
- Ditambah layanan `/floor_seg/mask_boxes` (kotak target tidak dianggap halangan saat pendekatan akhir) dan `/omni_mission/arm`
  (satu-satunya yang meminta `ros_mode`; setelah override/trip operator harus `arm` lagi; `resume` tidak pernah otomatis).

## C. Data fisik yang harus diukur (PRD §11) -> semua ditandai `TODO(lapangan)` di YAML
1. Ukuran lapangan, rintangan tetap, zona terlarang -> `omni_nav/config/field_spec.yaml` lalu `ros2 run omni_nav make_field_map`.
2. Posisi/orientasi/tinggi tag, keluarga + ukuran tag -> `omni_localization/config/tag_map.yaml`, `omni_vision/config/apriltag.yaml`.
3. Pose kamera di robot (x,y,z,pitch) -> `omni_description/config/robot.yaml`; lalu verifikasi dengan `calibration.verify_extrinsics`.
4. Kalibrasi kamera -> `ros2 run omni_vision calibrate_camera ...` (galat < 0,5 px) -> `omni_vision/config/camera_info.yaml`.
5. Ukuran fisik kotak Earth/Sky -> `box_size_cm` (field.yaml); jarak jepit/offset gripper -> `grip_distance_m`, `lateral_offset_m`.
6. Titik pencarian -> `omni_nav/config/search_points.yaml`.
7. ID USB ESP32 -> `omni_bringup/udev/99-omni-esp.rules`.
8. Batas kecepatan aman -> `bridge.yaml`, `nav2_params.yaml`, `mission.yaml` (tes memastikan Nav2/align <= batas bridge).
9. Dataset Earth, Sky, foto sudut pandang robot, foto latar; model hasil latih (`models/boxes_320.onnx`).

## D. Risiko teknis yang perlu validasi lapangan
- Yaw kotak ±3° dari solvePnP + kuadrilateral kontur: akurat pada muka tunggal yang jelas; bila sisi samping ikut tertangkap kontur,
  `refine_quad` jatuh ke bbox (yaw tak terukur, ditandai `refined=False`). Alternatif bila gagal: tempel tag kecil di muka kotak.
- Muka kotak 10 cm pada jarak < 0,3 m keluar dari bidang pandang (uji sintetis); dengan kotak nyata cek jarak jepit.
- floor_seg: kotak berwarna sama dengan lantai tidak terdeteksi (ultrasonik sebagai cadangan jarak dekat).
- MPPI 20 Hz di Pi 5 dengan toleransi xy 5 cm: ukur CPU (< 70%) dan, bila perlu, longgarkan toleransi/`time_steps`.
- Latensi bridge < 20 ms dan boot < 60 s: harus diukur di perangkat (`scripts/ready_check.py`, `phase0_monitor`).
