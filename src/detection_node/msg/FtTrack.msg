# /ft/track: 单目标轨迹
# 位置/速度都在相机系, 米和米每秒
std_msgs/Header header
uint32 id
bool tracking          # true = this frame has a matching observation, false = prediction only
geometry_msgs/Point position
geometry_msgs/Vector3 velocity
