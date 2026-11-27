# omni_ws — sistem ROS 2 (Jazzy) Omni-3X di Raspberry Pi 5

Implementasi `PRD Omni-3X Sistem ROS 2 di Raspberry Pi` (R-R1..R-R16). Firmware ESP32 ada di repo terpisah;
kontrak serial: `docs/ASUMSI_DAN_TODO.md` §A.

| Paket | Isi | Persyaratan |
|---|---|---|
| `omni_interfaces` | Status, BoxTrack(Array), action GoToBox/AlignToBox/PickBox | R-R13 |
| `omni_description` | URDF xacro (3 roda, kamera, 3 ultrasonik) | R-R2 |
| `omni_bridge` | serial JSON <-> ROS, konversi frame, kovarians, waktu, reconnect, `yaw_check` | R-R3 |
| `omni_localization` | EKF odom + EKF map, `tag_localizer`, `tag_map.yaml`, `check_tag_coverage` | R-R4, R-R7 |
| `omni_nav` | Nav2 (MPPI Omni), peta tetap + `make_field_map`, collision_monitor, BT pemulihan terbatas | R-R5, R-R8 |
| `omni_vision` | rektifier, `floor_seg` (/vision/scan), `box_detector`, kalibrasi, alat dataset/latih | R-R6, R-R9..R-R11 |
| `omni_mission` | AlignToBox (PI), FSM misi, server action, latch keselamatan | R-R12..R-R14 |
| `omni_bringup` | `real`/`sim` launch, profil `field.yaml`, systemd, udev, rosbag ring, pemantau CPU | R-R1, R-R15, R-R16 |

## Pakai
```bash
bash src/omni_bringup/scripts/setup_pi.sh   # Fase 0 (R-R1)
colcon build --symlink-install && source install/setup.bash
ros2 run omni_nav make_field_map src/omni_nav/config/field_spec.yaml src/omni_nav/config/maps
ros2 launch omni_bringup real.launch.py            # robot nyata
ros2 launch omni_bringup sim.launch.py sim_pkg:=<paket_sim>
ros2 service call /omni_mission/arm std_srvs/srv/SetBool "{data: true}"   # izinkan mode ROS (operator)
ros2 action send_goal /pick_box omni_interfaces/action/PickBox "{target: earth}"
```
Tes tanpa ROS (logika inti): `./run_tests.sh`.
