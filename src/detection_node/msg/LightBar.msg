# 一根灯条, 像素坐标 (原点在图像左上)
geometry_msgs/Point32 top       # midpoint of the top end
geometry_msgs/Point32 bottom    # midpoint of the bottom end
geometry_msgs/Point32 center    # bar center
float32 angle                   # angle from vertical (deg)
float32 length                  # bar length (px)
bool paired                     # true if used by at least one armor
