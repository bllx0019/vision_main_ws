# 一块装甲板, 由左灯条 + 右灯条拼出来 (像素坐标)
uint32 id                       # frame-local index, sorted by left bar
bool large                      # true = large armor
uint32 left_bar_index           # index into ArmorDetection.light_bars
uint32 right_bar_index          # index into ArmorDetection.light_bars
geometry_msgs/Point32[4] vertices   # clockwise, vertices[0] = top-left
geometry_msgs/Point32 center    # intersection of the two diagonals
float32 width                   # mean length of top and bottom edges (px)
float32 height                  # mean length of left and right edges (px)
float32 angle_long_size         # long edge angle from vertical (deg)
float32 angle_short_size        # short edge angle from vertical (deg)
float32 angle_mid               # angle of the bar-center line from vertical (deg)
