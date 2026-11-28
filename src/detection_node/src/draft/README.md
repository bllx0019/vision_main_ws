# draft：整车建模实验代码

这些文件**不参与当前 catkin 构建**，避免影响 HSV/YOLO 正常链路。

## 目录

```text
src/draft/solution_yolo_test.cpp     单板 EKF 基线副本
src/draft/modeling_test.cpp          10 维整车 EKF + 四板绑定
cfg/draft/modeling_test.cfg          整车建模动态参数
launch/draft/modeling_test.launch    建模测试 launch
```

## 当前正常链路

```text
use_yolo=false -> detection_hsv + solution
use_yolo=true  -> detection_yolo + solution_yolo
```

切换入口：

```bash
roslaunch detection_node pipeline.launch use_yolo:=false
# rqt_reconfigure -> pipeline_manager -> use_yolo
```

## 重新启用建模测试

1. 把 `cfg/draft/modeling_test.cfg` 移回 `cfg/`；
2. 在 `CMakeLists.txt` 的 `generate_dynamic_reconfigure_options` 中加回
   `cfg/modeling_test.cfg`；
3. 把 `src/draft/modeling_test.cpp`、`src/draft/solution_yolo_test.cpp`
   移回 `src/`，加回对应 `add_executable` 和链接；
4. 把 `launch/draft/modeling_test.launch` 移回 `launch/`；
5. `catkin build detection_node --force-cmake`。

`modeling_test.cpp` 依赖生成的头：

```cpp
#include<detection_node/modeling_testConfig.h>
```

所以不能只把 cpp 移回来而不恢复 cfg 生成。
