# /ft/detection 里的一块装甲板, 相机系
# id 只在帧内唯一, 不是跨帧 track id
uint32 id
bool is_red
bool is_large_armor

# position = tvec (米), orientation = rvec 转四元数
geometry_msgs/Pose pose
