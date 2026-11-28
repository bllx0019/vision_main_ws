# /ft/target: 当前锁定的装甲板 + T 秒后的预测
# valid=false: 目标被挡/丢了, 别拿来瞄准
std_msgs/Header header
bool valid
uint32 target_id
geometry_msgs/Point position
geometry_msgs/Point position_predict
