# RoboMaster 装甲板视觉识别与目标估计

## 项目简介

本项目是 RoboMaster 视觉系统中的一个完整实现，围绕装甲板检测、PnP 位姿解算、EKF 目标跟踪和 `/ft/*` 接口展开。项目要解决的不只是把装甲板框出来，还要把图像中的二维观测转换成稳定的三维目标状态，并持续输出给上层决策或火控程序。

系统同时支持两条识别链路。传统链路使用 HSV 颜色分割和灯条配对，神经网络链路使用 YOLO 关键点模型。两条链路独立运行，但共享同一套装甲板数据结构、PnP 解算、8D EKF、TF 发布和 `/ft/*` 消息接口。这样可以在不改变上层接收逻辑的情况下，对比传统方法和神经网络方法在检测稳定性、识别距离和误检率上的差异。

项目建立在 ROS Noetic 和 catkin 工作空间之上。原有的四个可执行节点保留，另外提供四个 nodelet 插件版本，用于需要减少进程和图像拷贝的场景。

## 项目点

- 提供 HSV 和 YOLO 两种装甲板检测后端，二者输出同一套接口。
- 打通从相机图像、装甲板检测、PnP 位姿、EKF 跟踪到 `/ft/*` 和 TF 的完整链路。
- 使用 IPPE PnP 和倾斜约束估计装甲板位姿，并输出稳定的右手系装甲板坐标系。
- 使用 8D EKF 对单块装甲板进行位置、速度、旋转角和角速度估计，支持丢失后的短时预测。
- 同时提供普通节点和 nodelet 两种部署方式；nodelet 版本按 OpenCV 依赖拆分 manager，避免符号冲突。
- 提供回放 bag、调试图、RViz 配置和完整的参数说明，便于复现和排查。
- 接口语义、坐标约定和已知限制都有对应文档，测试结果按实际回放记录，不冒充比赛指标。

## 效果展示

下面的图片来自本地回放和调试图，用于说明系统输出，不代表比赛中的命中率或击杀时间。

### 传统 HSV 链路

HSV 链路先提取红/蓝灯条，再根据灯条长度、面积、角度和间距配对装甲板。检测结果经过 PnP 后进入 EKF，调试图中会叠加装甲板框、位姿坐标轴和预测信息。

![HSV 链路的 PnP 与 EKF 调试画面](test_img/tradition_pose.png)

图 1  HSV 链路的检测、PnP 和 EKF 调试图

### YOLO 链路

YOLO 链路直接回归装甲板四角点和颜色/编号，不依赖灯条配对。检测结果经过同一套 PnP 和 EKF 处理后发布到 `/ft/*`。

![YOLO 链路的检测结果](test_img/nn_det.png)

图 2  YOLO 检测框、四角点和颜色/编号输出

![YOLO 链路的 PnP 与 EKF 调试画面](test_img/nn_pose.png)

图 3  YOLO 链路的位姿解算与 EKF 调试图

### 同帧对比

在同一帧图像上对比传统链路和 YOLO 链路的检测与位姿结果，可以直观看到两种方法在框选范围、角点稳定性和误检上的差异。

![HSV 与 YOLO 同帧对比](test_img/compare_same_frame.png)

图 4  同一帧图像上的传统方法与 YOLO 方法对比

## 系统组成

### 两条识别链路

两条链路使用相同的输入话题和输出接口，但检测器和解算器分别独立：

```text
HSV:
  /hk_camera/image_raw/compressed
    -> detection_hsv
    -> /detection_node/armor_detection
    -> solution
    -> PnP + 8D EKF + /ft/* + camera -> armor_<id> TF

YOLO:
  /hk_camera/image_raw/compressed
    -> detection_yolo
    -> /detection_node/armor_detection
    -> solution_yolo
    -> PnP + 8D EKF + /ft/* + camera -> armor_<id> TF
```

HSV 链路由 `detection_hsv` 和 `solution` 组成，YOLO 链路由 `detection_yolo` 和 `solution_yolo` 组成。两条链路不要同时启动，否则会争用同一个检测结果话题和 TF 名称。

### 处理流程

1. 相机驱动发布压缩图像和 `camera_info`。
2. 检测器从图像中提取装甲板，输出编号、颜色、大小和四个角点。
3. 解算器根据角点和相机内参执行 PnP，得到装甲板在相机系下的位姿。
4. 8D EKF 对每个装甲板维护位置、速度、旋转角和角速度，并在观测丢失时进行短时预测。
5. 解算器发布 `/ft/detection`、`/ft/track`、`/ft/target`、`/ft/debug/image`、`/ft/debug/marker` 以及 TF。
6. RViz 或上层程序订阅这些结果，完成显示、决策或火控。

### 设计思路与取舍

保留两条识别链路，是为了把“检测器”从后续的位姿和跟踪逻辑里单独拿出来比较。HSV 链路依赖颜色、灯条长度和几何关系，逻辑透明，调参直接，适合分析误检来源；YOLO 链路直接回归四角点，对光照和背景变化更宽容，但需要模型文件、额外的 OpenCV 5.1 运行库和更长的启动链路。两条链路共用 PnP、EKF 和 `/ft`，因此可以在同一帧、同一套接口约定下比较检测差异，而不用维护两套上层接口。

检测之后没有直接把二维框交给上层，而是做 PnP。装甲板的宽高和灯条几何是已知的，图像中的四个角点可以提供足够的约束；IPPE 再加上倾斜约束，可以在单目相机下得到比较稳定的位姿。输出的装甲板坐标系采用右手系，`z` 轴指向板面法向，方便后续 TF 和可视化。

跟踪部分采用单装甲板 8D EKF，状态包括位置、速度、旋转角和角速度。这样做的原因很实际：完整车体模型需要估计旋转中心、四块装甲板的半径和高度差，状态维度和调试成本都会明显增加；而本项目当前更关心单块装甲板的稳定跟踪和短时预测。预测时会把装甲板的切向运动一并考虑，观测丢失后保持若干帧，再决定是否切换目标。这个选择也带来了已知限制：目标 ID 可能在丢失后变化，预测位置是弹道命中点，而不是固定的 `T=0.1 s` 外推。

nodelet 版本的目的不是再实现一套算法，而是减少图像复制和进程切换。HSV 的检测与 solution 可以放在同一个 manager；YOLO 链路因为检测器链接 OpenCV 5.1，而 `cv_bridge` 使用系统 OpenCV 4.2，只能拆成两个 manager。这是一个由依赖决定的工程约束，不是算法上的分层。

项目也不再使用 `pipeline_manager` 之类的统一调度器。两条链路各自有明确的 launch，启动哪个后端、加载哪些节点都写在 launch 里，排查问题时不需要先猜当前进程加载了哪套插件。

### nodelet 版本

普通节点版本使用四个独立进程：

```text
detection_hsv
solution
detection_yolo
solution_yolo
```

nodelet 版本提供四个插件：

```text
detection_node/DetectionHsvNodelet
detection_node/SolutionNodelet
detection_node/DetectionYoloNodelet
detection_node/SolutionYoloNodelet
```

HSV 的检测和 solution 可以放在同一个 manager 中。YOLO 的检测和 solution 必须拆成两个 manager，因为 `detection_yolo` 链接 OpenCV 5.1，而 `solution_yolo` 通过 `cv_bridge` 使用系统 OpenCV 4.2；同一进程加载会争用 OpenCV 符号，导致运行时崩溃。

nodelet 版本沿用原节点的全局状态，因此一个 manager 中只应加载一个同类实例。

## 开始

### 环境要求

- Ubuntu 20.04
- ROS Noetic
- catkin
- C++ 编译器
- 系统 OpenCV 4.2
- `cv_bridge`、`image_transport`、`tf2_ros`、`dynamic_reconfigure`
- RViz，可选，仅用于可视化
- OpenCV 5.1，仅 `detection_yolo` 使用，默认路径为 `/opt/opencv-5.1`

神经网络模型默认放在 `model/armor_fp32.onnx`，大小约 13 MB。模型和 bag 默认被 `.gitignore` 忽略，需要按当前机器路径自行放置。没有图形环境时，给 launch 加 `rviz:=false`。

### 编译

```bash
source /opt/ros/noetic/setup.bash
cd ~/vision_main_ws
catkin build detection_node
source devel/setup.bash
```

编译目标包括：

```text
detection_hsv
solution
detection_yolo
solution_yolo
```

nodelet 插件会随 `detection_node` 一起编译，插件描述文件安装在包的 `nodelet_plugins.xml` 中。

### 启动 HSV 链路

```bash
roslaunch detection_node vision_basic.launch use_blue:=false
```

该 launch 启动 `detection_hsv`、`solution` 和 RViz，默认发布 `/ft/*` 和 `camera -> armor_<id>` TF。

使用 bag 回放时，需要把相机命名空间切到 bag 中的实际命名空间，并启用仿真时间：

```bash
roslaunch detection_node vision_basic.launch \
  use_sim_time:=true camera_ns:=/hk_camera_ca use_blue:=false

# 另一个终端
rosbag play --clock -r 0.4 bag/red_4.bag
```

常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_blue` | `false` | `false` 检测红/橙，`true` 检测蓝 |
| `camera_ns` | `/hk_camera` | 相机命名空间 |
| `use_sim_time` | `false` | 回放 bag 时必须设为 `true`，并给 `rosbag play --clock` |
| `publish_ft` | `true` | 是否发布 `/ft/*` 和 `camera -> armor_<id>` |
| `debug_image` | `$(arg camera_ns)/image_pre_debug` | `solution` 的调试图话题 |
| `rviz` | `true` | 是否启动 RViz |

### 启动 YOLO 链路

```bash
roslaunch detection_node vision_yolo.launch use_blue:=true
```

该 launch 启动 `detection_yolo`、`solution_yolo` 和 RViz，输出：

- `/hk_camera/image_yolo_debug`：YOLO 检测框、四角点、颜色和编号
- `/hk_camera/image_yolo_pre_debug`：YOLO + PnP + EKF 的 HUD 和位姿坐标轴
- `/detection_node/armor_detection`：YOLO 检测结果
- `/ft/detection`、`/ft/track`、`/ft/target`、`/ft/debug/image`
- `camera -> armor_<id>` TF 和 `armor_pred_<slot>` TF

YOLO 常用参数：

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_blue` | `true` | `true` 检测蓝，`false` 检测红 |
| `camera_ns` | `/hk_camera` | 相机命名空间 |
| `use_sim_time` | `false` | 回放 bag 时设为 `true` |
| `model_path` | `model/armor_fp32.onnx` | ONNX 模型路径 |
| `publish_ft` | `true` | 是否发布 `/ft/*` 和 `camera -> armor_<id>` |
| `input_width` / `input_height` | `640` / `480` | 模型输入尺寸 |
| `pad_value` | `124` | 等比缩放后的居中补边灰度 |
| `rviz` | `true` | 是否启动 RViz |

模型输入输出、预处理、后处理和耗时说明见 [`docs/README_NN.md`](docs/README_NN.md)。

### 传统 / 神经网络切换

`vision_exam.launch` 通过 `mode` 参数选择后端，两条分支发布同一套 `/ft/*`：

```bash
# 传统 HSV + solution
roslaunch detection_node vision_exam.launch mode:=tradition use_blue:=false rviz:=false

# 神经网络 YOLO + solution_yolo
roslaunch detection_node vision_exam.launch mode:=nn use_blue:=false rviz:=false
```

bag 回放示例：

```bash
roslaunch detection_node vision_exam.launch \
  mode:=nn use_sim_time:=true camera_ns:=/hk_camera_ca use_blue:=false

rosbag play --clock -r 0.4 bag/red_4.bag
```

`mode` 只接受 `tradition` 或 `nn`。切换后端需要重新启动 launch，不能在同一进程中热切换。

### 只跑底层链路

```bash
# 只跑 HSV 检测 + solution
roslaunch detection_node solution_debug.launch use_blue:=false

# 只跑 YOLO 检测 + solution_yolo
roslaunch detection_node yolo_debug.launch use_blue:=true
```

`vision_basic.launch` 和 `vision_yolo.launch` 是带 RViz 的一键封装，`solution_debug.launch` 和 `yolo_debug.launch` 是底层 launch。

### 启动 nodelet 版本

```bash
# HSV nodelet
roslaunch detection_node vision_basic_nodelet.launch use_blue:=false

# YOLO nodelet
roslaunch detection_node vision_yolo_nodelet.launch use_blue:=true

# YOLO nodelet + bag
roslaunch detection_node vision_yolo_nodelet.launch \
  use_sim_time:=true camera_ns:=/hk_camera_ca use_blue:=false
```

### 选择建议

- 需要完整 `/ft` 接口：使用 `vision_exam.launch mode:=tradition|nn`，或对应的独立 launch。
- 只验证传统 HSV：使用 `vision_basic.launch`。
- 只验证 YOLO 检测和解算：使用 `vision_yolo.launch`。
- 需要减少进程和图像拷贝：使用 nodelet 版本。
- 需要切换后端：先结束当前 launch，再启动另一个。项目不再使用 `use_yolo`、`pipeline_manager` 或 `pipeline.launch`。

## `/ft/*` 接口

`/ft/*` 是给上层算法使用的三维目标接口，不是图像话题。消息定义在 `src/detection_node/msg/`：

```text
FtArmor.msg       uint32 id, bool is_red, bool is_large_armor, geometry_msgs/Pose pose
FtDetection.msg   std_msgs/Header header, FtArmor[] detections
FtTrack.msg       Header, id, tracking, Point position, Vector3 velocity
FtTarget.msg      Header, valid, target_id, Point position, Point position_predict
```

| 话题 | 类型 | 内容 | 用途 |
| --- | --- | --- | --- |
| `/ft/detection` | `detection_node/FtDetection` | 每帧所有 PnP 有效装甲板的 ID、颜色、大小和相机系位姿 | 给上层算法或 `/ft` 接口 |
| `/ft/track` | `detection_node/FtTrack` | 单目标滤波后的位置、速度和是否观测到 | 跟踪结果 |
| `/ft/target` | `detection_node/FtTarget` | 锁定目标、当前位置和预测位置 | 目标选择与提前量 |
| `/ft/debug/image` | `sensor_msgs/Image` | 当前链路的调试图 | 调试显示 |
| `/ft/debug/marker` | `visualization_msgs/Marker` | 预测装甲板位置的绿色球 | RViz |
| `camera -> armor_<id>` | TF | 每帧 PnP 的相机系位姿 | RViz 和坐标变换 |

几个容易混淆的点：

- `/ft/detection`、`/ft/track`、`/ft/target` 是三维数据，不是图像。
- `/ft/debug/image` 是调试图，不是新的检测结果。
- HSV 链的 `/ft/debug/image` 来自 `solution`，与 `/hk_camera/image_pre_debug` 同图。
- YOLO 链的 `/ft/debug/image` 来自 `solution_yolo`，与 `/hk_camera/image_yolo_pre_debug` 同图。
- `/ft/detection.pose.position` 是 PnP 的 `tvec`，单位为米。
- `/ft/detection.pose.orientation` 是 PnP 的 `rvec` 转换得到的四元数。
- `/ft/detection.header.stamp` 使用输入图像时间戳，不是 `ros::Time::now()`。
- `/ft/track.tracking=true` 表示本帧有观测命中，`false` 表示当前是纯预测或保持。
- `/ft/target.valid=false` 表示当前没有可用观测目标。
- `/ft/target.position_predict` 是弹道命中点预测，不是固定 `T=0.1 s` 的外推，具体见“已知限制”。

### 坐标系与帧名

相机系采用 ROS optical frame：`x` 向右、`y` 向下、`z` 向前，右手系。

装甲板坐标系：`x` 沿板面水平、`y` 沿板面竖直、`z` 为板面法向，右手系。

`red_4.bag` 的 `camera_info` 帧名是 `hk_camera_ca`，但 bag 的 `/tf` 树中没有这个帧。`solution` 在发布 `/ft/*` 和 TF 时会回退到实际存在的 `camera_optical_frame`，而 `/ft/debug/image` 保留输入图像的原始帧名。

因此可能出现：

```bash
rostopic echo /ft/detection/header/frame_id
# camera_optical_frame

rostopic echo /ft/debug/image/header/frame_id
# hk_camera_ca
```

这是目前已知的帧名不一致点，不影响图像查看。做 TF 查询时以 `/ft/detection` 的 header 为准。

## 参数与调试

### 检测、PnP 与 EKF

`vision_basic.launch` 和 `solution_debug.launch` 使用 `src/detection_node/config/vision_basic.yaml`。主要字段如下：

```text
min_area                20       # 最小轮廓面积，动态参数
red_h_min/max, red_s/v ...       # 红/橙 HSV 范围
blue_h_min/max, blue_s/v ...     # 蓝 HSV 范围
armor_size_ratio        3.0      # 大/小装甲板宽度比
pnp_max_reproj          2.0      # PnP 重投影门限
pnp_min_dist/max_dist    0.30/8.0
pnp_auto_size           true
armor_small_w           0.120    # 小装甲板宽度，米
armor_large_w           0.235    # 大装甲板宽度，米
armor_h                 0.058    # 灯条长度/高度，米
armor_tilt              15.0     # PnP 倾斜约束，度
ekf_armor_radius        0.15     # 装甲板旋转半径，米
predict_hold_frames     10
predict_switch_ratio    1.2
q_accel_noise           0.6
q_yaw_accel_noise       1.2
r_meas_noise            0.12
r_yaw_noise             0.12
pre_debug_fps           30
```

运行时可以用 `rqt_reconfigure` 调整：

```bash
rosrun rqt_reconfigure rqt_reconfigure
```

选择 `detection_hsv` 可以调 HSV、`min_area` 和配对参数；选择 `solution` 可以调预测相关参数。

### YOLO

`detection_yolo` 的常用参数：

```text
~model_path      默认 <workspace>/model/armor_fp32.onnx
~use_blue        true 表示蓝，false 表示红
~conf_thresh     0.45
~color_thresh    0.30
~id_thresh       0.30
~nms_thresh      0.45
~max_det         20
```

模型细节、训练数据格式和前后处理说明见 [`docs/README_NN.md`](docs/README_NN.md)。

### 常用查看命令

```bash
rqt_image_view /hk_camera/image_pre_debug
rqt_image_view /hk_camera/image_yolo_debug
rqt_image_view /hk_camera/image_yolo_pre_debug
rqt_image_view /ft/debug/image

rostopic hz /ft/detection
rostopic echo /ft/detection
rostopic echo /ft/track
rostopic echo /ft/target
rosrun tf tf_echo camera_optical_frame armor_0
```

## 目录结构

```text
src/detection_node/
├── src/
│   ├── detection_hsv.cpp          # HSV 灯条/装甲板检测
│   ├── detection_yolo.cpp         # YOLO 关键点检测
│   ├── solution.cpp               # HSV 链 PnP + 8D EKF + /ft + TF
│   ├── solution_yolo.cpp          # YOLO 链 PnP + 8D EKF + /ft + TF
│   └── nodelets/                  # 四个 nodelet 实现
├── msg/                           # FtArmor / FtDetection / FtTrack / FtTarget
├── launch/
│   ├── vision_basic.launch        # HSV 一键启动 + /ft + RViz
│   ├── vision_yolo.launch         # YOLO 一键启动 + /ft + RViz
│   ├── vision_basic_nodelet.launch
│   ├── vision_yolo_nodelet.launch
│   ├── solution_debug.launch      # HSV 底层 launch
│   └── yolo_debug.launch          # YOLO 底层 launch
├── config/vision_basic.yaml       # 检测、PnP、EKF 参数
├── rviz/vision_basic.rviz         # RViz 配置
└── nodelet_*.xml                  # pluginlib 插件描述
```

文档和实验记录：

```text
docs/
├── 流程.md                        # 全链路、变量、函数、算法说明
├── PROJECT_STRUCTURE.md           # 项目结构和归档规则
├── README_EKF.md                  # EKF 设计与调参
├── README_YOLO.md                 # YOLO 模型、尺寸和建模测试
├── README_NN.md                   # 神经网络协议、前后处理和耗时
├── README_ver.md                  # 基础功能和 /ft 对接说明
├── README_RVIZ.md                 # RViz 从零搭建
├── SUBMISSION_AUDIT.md            # 提交前审计和待办
├── SUBMISSION_GUIDE.md            # 提交与录制操作手册
└── tf_rotation_lag_solution.md    # TF 旋转和滞后分析
```

## 已验证内容

- `catkin build detection_node` 通过，无编译警告。
- `vision_basic.launch` 能启动 `detection_hsv`、`solution` 和 RViz。
- 在 `red_4.bag` 上，`/ft/detection`、`/ft/track`、`/ft/target`、`/ft/debug/image` 和 `/ft/debug/marker` 均有输出。
- TF 中存在 `camera_optical_frame -> armor_0`。
- `vision_yolo.launch` 能启动 `detection_yolo`、`solution_yolo` 和 RViz，输出 `/hk_camera/image_yolo_pre_debug` 与 `/ft/*`。
- `vision_basic_nodelet.launch` 能在单个 manager 中加载 HSV 检测和 solution，`/ft/target valid=true`。
- `vision_yolo_nodelet.launch` 能在两个 manager 中加载 YOLO 检测和 solution，`/ft/target valid=true`。
- 普通 launch 和 nodelet launch 使用两套独立进程，不能同时加载。

回放 bag 的通用命令：

```bash
roslaunch detection_node vision_basic.launch \
  use_sim_time:=true camera_ns:=/hk_camera_ca use_blue:=false rviz:=false

rosbag play --clock -r 0.4 bag/red_4.bag
```

蓝方链路目前只用 `use_blue` 做了基本切换验证，还没有像红方一样进行同等强度的专项回放测试。

## 已知限制

1. `/ft/target` 的 `position_predict` 是弹道命中点预测，不是规范要求的固定 `T=0.1 s` 外推。
2. `/ft/track` 和 `/ft/target` 基于单装甲板 8D EKF，不是旋转车体中心或四板统一建模；轨迹丢失后目标 ID 可能变化。
3. 两条链都发布 `/ft/*`，但 YOLO 链的编号和颜色来自网络分类。低光、遮挡时可能比传统链更容易漏检或认错，不能把网络 `id` 当作真实车号。
4. `/ft/detection` 由 `UpdatePrediction3D` 调用；`predict_enable=false` 或 camera_info 缺失时可能停止发布。
5. `/ft/debug/image` 保留输入 frame 名 `hk_camera_ca`，`/ft/detection` 和 TF 使用回退后的 `camera_optical_frame`。
6. 回放必须同时使用 `rosbag play --clock` 和 `use_sim_time:=true`；`red_1&3.bag` 没有 TF，TF 相关显示会退化为无。
7. P95 耗时统计、`rqt_graph`、演示视频和最终提交材料仍在补齐。
8. nodelet 版本是对原节点的封装，沿用全局状态；一个 manager 只能加载一个同类实例。

## 后续工作

当前的系统已经能跑通两条完整链路，但还有几项工作没有收尾。首先是把 `/ft/target` 的预测语义统一起来：现在输出的是弹道命中点，后续会提供固定 `T` 的外推模式，方便和规范接口或其它模块对接。其次是跟踪模型，单装甲板 8D EKF 在目标切换和长时间丢失时仍会丢 ID，下一步会评估四装甲板统一建模的收益和调试成本。

工程侧还会补三件事：完成蓝方链路的专项回放验证；把 P95 耗时、`rqt_graph` 和演示视频整理成可复现的评测材料；清理 nodelet 版本对全局状态的依赖，避免同一 manager 中误加载多个实例。这些工作不会改变现有 `/ft` 接口，但会让系统更容易复现和提交。

## 相关文档

- 全链路、变量、函数和算法说明：[`docs/流程.md`](docs/流程.md)
- EKF 状态、Q/R、换板和预测：[`docs/README_EKF.md`](docs/README_EKF.md)
- YOLO 模型、类别、尺寸和建模实验：[`docs/README_YOLO.md`](docs/README_YOLO.md)
- 神经网络输入输出、前后处理、`/ft` 接入和耗时：[`docs/README_NN.md`](docs/README_NN.md)
- 基础功能和 `/ft` 接口：[`docs/README_ver.md`](docs/README_ver.md)
- RViz 从零搭建：[`docs/README_RVIZ.md`](docs/README_RVIZ.md)
- 目录和归档规则：[`docs/PROJECT_STRUCTURE.md`](docs/PROJECT_STRUCTURE.md)
- 提交前审计和待办：[`docs/SUBMISSION_AUDIT.md`](docs/SUBMISSION_AUDIT.md)
- 提交与录制操作手册：[`docs/SUBMISSION_GUIDE.md`](docs/SUBMISSION_GUIDE.md)
- TF 旋转和滞后分析：[`docs/tf_rotation_lag_solution.md`](docs/tf_rotation_lag_solution.md)

## 参考与致谢

这个项目的算法、工程实现和 README 组织方式参考过下面这些开源项目。当前主链路仍然以单装甲板 8D EKF 为主，没有直接搬用完整的整车模型。

### 算法与工程参考

| 项目 | 仓库 | 参考内容 |
| --- | --- | --- |
| 同济大学 SuperPower `sp_vision_25` | [GitHub](https://github.com/TongjiSuperPower/sp_vision_25) | 全车 `Target` 状态、四装甲板投影与按板号匹配、预测时选择目标板的思路。早期建模按它的状态结构做过推导；当前主链路保留的是简化后的单装甲板 8D EKF，没有直接使用其 11 维整车状态。README 的章节组织也参考了该项目的开源项目页，正文没有复制。 |
| WUST-RM `awakening` | [状态估计文档](https://github.com/WUST-RM/awakening/blob/main/docs/algorithm/estimation.md) | “同一辆车的多块装甲板不是独立目标，而是同一刚体的多个观测面”这一思路；用它解释多板观测、半径差和高度差为什么不能按独立目标处理。当前代码没有实现它的完整模型。 |
| 深圳大学 `RP_Infantry_Plus` | [GitHub](https://github.com/yarkable/RP_Infantry_Plus) | 传统视觉的工程链路：颜色/灰度通道、灯条提取、灯条配对和 PnP 角度解算；HSV 链路的参数取舍和调参顺序参考了这套做法。 |
| 天津理工 `tup-vision` | [GitHub](https://github.com/tup-robomaster/tup-vision-2023-based) | 跟踪状态机（Tracking / Predicting / Lost / TempLost）和匹配失败后重置的思路；当前 EKF 的丢失预测和重置逻辑是简化版，没有照搬 Singer 模型。 |

更细的建模对照、状态量差异和“为什么没有直接上整车模型”记在归档的建模笔记里；这份 README 只保留和当前代码有关的结论，避免把实验阶段的方案写成已经落地的实现。

### 运行依赖

除算法参考外，运行依赖主要是 ROS Noetic、OpenCV 4.2、OpenCV 5.1，以及 ROS 的 `cv_bridge`、`image_transport`、`nodelet`、`pluginlib`、`tf2`、`rviz` 和 `dynamic_reconfigure`。这些依赖都是各自项目的开源软件，许可证以各自仓库为准；本仓库不转载它们的源码。

其中 OpenCV 4.2 用于 HSV 链路和 ROS 自带组件，OpenCV 5.1 只给 YOLO 检测节点使用。两套 OpenCV 的 ABI 不同，不能在同一进程里混用，这也是 nodelet 版本要拆 manager 的原因。
