# 一对候选灯条 (收或拒)
uint32 left_bar_index       # index into ArmorDetection.light_bars
uint32 right_bar_index      # index into ArmorDetection.light_bars
bool accepted               # true = passed all seven criteria
int32 armor_index           # index into ArmorDetection.armors, or -1
bool all_criteria_pass      # all seven criteria passed
bool[7] criteria            # 1 length ratio, 2 angle diff, 3 same tilt, 4 gap,
                            # 5 long-edge angle, 6 edge dy, 7 center line
float32 gap_ratio           # criterion 4 measured value
float32 angle_diff          # criterion 2 measured value (deg)
float32 len_ratio           # criterion 1 measured value
float32 long_angle          # criterion 5 measured value (deg)
float32 edge_dy             # criterion 6 measured value (px)
float32 mid_angle           # criterion 7 measured value (deg)
