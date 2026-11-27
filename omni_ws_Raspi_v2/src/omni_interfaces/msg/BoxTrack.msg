# Satu kotak stabil (R-R11). header.frame_id = base_link, pose_base relatif base_link.
# Konvensi pose: sumbu +x kerangka kotak = normal muka kotak mengarah KELUAR (ke robot).
std_msgs/Header header
uint32 track_id
string class_name       # earth_box | sky_box
float32 confidence
uint32 stable_frames
geometry_msgs/Pose pose_base
bool map_valid          # true bila lokalisasi baik dan pose_map terisi
geometry_msgs/Pose pose_map
