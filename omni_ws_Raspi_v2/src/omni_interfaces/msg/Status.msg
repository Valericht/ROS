# Status robot dari pesan "s" ESP32 (R-R3). Diterbitkan bridge di /robot/status.
std_msgs/Header header
bool link_ok            # serial tersambung dan pesan diterima
bool pv_ok              # versi protokol cocok (pv)
uint8 pv                # versi protokol dari firmware
bool ros_mode           # firmware sedang di mode ROS
bool safety_trip        # pengaman trip (terkunci sampai resume manusia)
string safety_reason
bool gripper            # gripper aktif (solenoid)
uint8 deny              # kode penolakan terakhir (0 = tidak ada)
string deny_text
float32 encoder_trust   # 0..1
bool slip
bool pose_degraded
bool pose_valid
bool pose_jump
uint32 overflow         # ofl: pesan serial dibuang firmware
uint8  nav_phase        # v2: 0..5 (5 = HOLD_VISION)
uint8  wp_id            # v2: waypoint aktif, 0 = tidak ada
bool   hold             # v2: true = ESP menerima vel (hold di waypoint vision)
uint32 arrival_seq      # v2: naik tiap tiba di waypoint vision
