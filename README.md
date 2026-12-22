# RM Vision · 太和机甲战队视觉系统

RM Vision 是一个 ROS 2 Humble 工作区，用于 RoboMaster 装甲板识别、三维位姿估计、目标跟踪和云台轨迹规划。工作区包含 15 个 ROS 包，提供传统视觉和 YOLO26 两条检测路径。两者共用检测消息、跟踪器和串口接口。

> **验证范围**　主机回归和伪串口测试覆盖了反馈失效、撤销、恢复及退出流程。实车闭环尚未验收。下文的构建与回归命令不连接真实串口。

[环境](#环境) · [快速验证](#快速验证) · [完整构建](#完整构建) · [数据流](#数据流) · [无硬件运行](#无硬件运行) · [重构与回归](#重构与回归)

## 环境

推荐在 Ubuntu 22.04 x86_64 上使用 Bash，从工作区根目录执行以下命令。首次构建请打开新终端，避免加载其他工作区的 `install/setup.bash`。

| 范围 | 依赖 |
| --- | --- |
| 通信与主机测试 | ROS 2 Humble、GCC/G++、CMake、colcon、Python 3、Asio、Eigen。控制包使用 C++17 |
| 检测与跟踪 | ROS 图像消息、TF2、OpenCV、相机标定数据 |
| YOLO26 CPU | OpenVINO 2026.4.1、独立安装的 OpenCV 4.12、[模型资源包](src/models/rm_vision_models/) |
| 硬件采集 | 海康相机及匹配架构的 SDK。无硬件入口可跳过设备连接 |

已安装 ROS 2 Humble 后，准备基础工具。首次使用 rosdep 时先执行一次 `sudo rosdep init`。

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y build-essential cmake git curl libasio-dev libeigen3-dev \
  python3-colcon-common-extensions python3-rosdep python3-yaml
rosdep update
```

## 快速验证

只检查接口、串口与规划模块时，可以跳过相机和推理环境。先检查包依赖方向，再运行独立的主机协议测试。结果写入临时目录，避免覆盖仓库里的验证记录。

```bash
source /opt/ros/humble/setup.bash
python3 tools/check_architecture.py
results_dir="$(mktemp -d)"
python3 tools/test_world_contract.py --result "$results_dir/world-contract.json"
```

编译串口节点及其工作区依赖，并运行协议相关的两项 CTest。

```bash
rosdep install --from-paths src/transport src/interfaces/auto_aim_interfaces \
  src/control/rm_serial_driver --ignore-src --rosdistro humble -y
colcon build --base-paths src --packages-up-to rm_serial_driver \
  --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/rm_serial_driver --output-on-failure --no-tests=error \
  -R '^(serial_packet_stream_test|world_trajectory_contract_test)$'
```

有配套 MCU 源码时，可给 [协议测试脚本](tools/test_world_contract.py) 增加 `--firmware PATH`，其中 `PATH` 指向包含 `MDK-ARM/infantry.uvprojx` 的工程根目录。该项在主机上链接固件解析器，不会烧录设备。

## 完整构建

构建整个工作区时，colcon 会编译 YOLO26 包，即使运行时选择传统检测器也需要满足其编译依赖。以下两个安装脚本会联网下载依赖，适用于上述 x86_64 环境。已有匹配安装时可跳过这两个脚本。

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
bash tools/install_openvino.sh
bash tools/build_opencv_dnn.sh
source tools/setup_local.sh
colcon build --base-paths src --parallel-workers 2 --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
```

[环境脚本](tools/setup_local.sh) 从工作区的上一级目录读取 `.deps/openvino-2026.4.1` 和 `.deps/opencv-4.12-openvino`。若 CMake 找不到 OpenCV，请检查 `$RM_VISION_OPENCV_DNN_DIR/lib/cmake/opencv4/OpenCVConfig.cmake`。该包的 [CMake 配置](src/perception/yolo26_dnn_detector/CMakeLists.txt) 只搜索指定目录。

## 数据流

```mermaid
flowchart LR
    I["图像与标定"] --> D["传统检测器或 YOLO26"]
    D -->|/detector/armors| T["坐标变换与目标估计"]
    D -->|/detector/armors| G["检测有效性检查"]
    T -->|/tracker/target| P["参考生成与 MPC"]
    G --> P
    P -->|A6| M["MCU"]
    M -->|5A / 5B| S["串口接收"]
    S -->|5A 姿态 TF| T
    S --> F["反馈状态与诊断"]
    F -->|有效性与初始状态| P
```

串口节点同时订阅检测和跟踪消息。只发布 `Target` 无法覆盖完整的数据链路。跟踪器还需要图像采集时刻可用的坐标变换。

| 话题 | ROS 消息类型 | 作用 |
| --- | --- | --- |
| `/image_raw` | `sensor_msgs/msg/Image` | 输入图像 |
| `/camera_info` | `sensor_msgs/msg/CameraInfo` | 相机内参与畸变参数 |
| `/detector/armors` | [Armors](src/interfaces/auto_aim_interfaces/msg/Armors.msg) | 每帧的[装甲板位姿与质量信息](src/interfaces/auto_aim_interfaces/msg/Armor.msg) |
| `/tracker/target` | [Target](src/interfaces/auto_aim_interfaces/msg/Target.msg) | 目标状态、跟踪标记、观测接受标记与质量 |
| `/serial_driver/planner_status` | `std_msgs/msg/String` | 规划结果或拒绝原因 |
| `/serial_driver/mpc_frame` | `std_msgs/msg/String` | 启用 `diagnostics.mpc_frame` 后输出的单帧 JSON 诊断 |

### 坐标与串口约定

跟踪器默认将观测变换到 `odom`。串口节点根据 5A 姿态发布 `odom → gimbal_link`，相机安装关系由 [URDF](src/description/rm_gimbal_description/urdf/) 和 [启动参数](src/bringup/rm_vision_bringup/config/launch_params.yaml) 描述。

| 帧头 | 方向 | 长度 | 内容 |
| --- | --- | ---: | --- |
| `0x5A` | MCU → 主机 | 16 字节 | 姿态、状态标志及辅助信息 |
| `0x5B` | MCU → 主机 | 22 字节 | 扩展姿态、角速度、序号与 MCU 时间 |
| `0xA6` | 主机 → MCU | 38 字节 | 有效标记、序号、时间信息及双轴角度、速度、加速度 |

A6 的 Pitch 与 5A 共用世界水平角约定，角度单位为弧度。DM 机械限位由 MCU 处理。A6 固定 `ttl_ms=40`，该字段约束单帧有效期，无法替代对输入反馈新鲜度的检查。修改接口前请核对[接收帧](src/control/rm_serial_driver/include/rm_serial_driver/protocol/packet.hpp)、[发送帧](src/control/rm_serial_driver/include/rm_serial_driver/protocol/trajectory_packet.hpp)与[世界角契约](src/control/rm_serial_driver/include/rm_serial_driver/protocol/world_trajectory_contract.hpp)。

## 无硬件运行

完成全量构建后，可在独立 ROS 域中启动传统检测器、跟踪器和机器人状态发布器。请选择本机未使用的域，回放端也应使用同一组环境变量。

```bash
source tools/setup_local.sh
export ROS_LOCALHOST_ONLY=1
export ROS_DOMAIN_ID=117
ros2 launch rm_vision_bringup no_hardware.launch.py
```

[无硬件入口](src/bringup/rm_vision_bringup/launch/no_hardware.launch.py) 不启动相机、串口或数据源。若没有录包回放，节点会等待输入。回放时检查图像、相机信息和时间对应的 TF 是否齐全，尤其是通常由串口节点提供的动态姿态。

| 启动文件 | 检测路径 | 启动相机和串口 |
| --- | --- | --- |
| [no_hardware.launch.py](src/bringup/rm_vision_bringup/launch/no_hardware.launch.py) | `armor_detector` | 否 |
| [vision_bringup.launch.py](src/bringup/rm_vision_bringup/launch/vision_bringup.launch.py) | `armor_detector` | 是 |
| [yolo26_cpu_bringup.launch.py](src/bringup/rm_vision_bringup/launch/yolo26_cpu_bringup.launch.py) | `yolo26_dnn_detector` | 是 |

[节点参数](src/bringup/rm_vision_bringup/config/node_params.yaml) 当前选择 `openvino_int8` 和 `tracker.use_core_estimator: true`。硬件入口按 [camera_profile](src/bringup/rm_vision_bringup/config/camera_profiles/) 覆盖相机基础参数。排查位姿偏差时，先核对实际分辨率、裁剪位置和标定文件是否匹配。

## 重构与回归

| 改动范围 | 代码入口 | 优先检查 |
| --- | --- | --- |
| 消息与模型 | [interfaces](src/interfaces/) · [models](src/models/) | 字段语义、模型安装路径、类别表 |
| 采集与检测 | [perception](src/perception/) | 图像格式、预处理、PnP 位姿与质量字段 |
| 跟踪与估计 | [armor_tracker](src/tracking/armor_tracker/) · [rm_auto_aim_core](src/tracking/rm_auto_aim_core/) | TF 时间、状态初始化、观测拒绝与重建 |
| 规划与通信 | [control](src/control/rm_serial_driver/) · [transport](src/transport/) | 反馈失效、撤销帧、分包、短写与退出行为 |
| 节点装配 | [bringup](src/bringup/rm_vision_bringup/) · [description](src/description/) | 参数覆盖顺序、节点名称、坐标树 |

建议将纯算法测试与 ROS 节点集成测试分开。全量构建后可分别执行以下回归。

```bash
ctest --test-dir build/yolo26_dnn_detector --output-on-failure --no-tests=error \
  -R '^(test_pnp_filter|test_dnn_preprocess|test_image_validation)$'
ctest --test-dir build/armor_tracker --output-on-failure --no-tests=error \
  -R '^(test_measurement_noise|test_confidence_ekf|test_tracker_initialization)$'
ctest --test-dir build/rm_serial_driver --output-on-failure --no-tests=error
```

### 串口节点与反馈失效回归

[串口节点](src/control/rm_serial_driver/src/ros/rm_serial_driver.cpp) 在规划前和写入前检查反馈。估计器尚未就绪、反馈超过 20 ms、目标或检测过期时，节点会在串口可写的情况下发送 `valid=0` 的 A6 撤销帧。物理断线时无法发送，仍需 MCU 执行 40 ms 到期保护。检测门控同时检查采集时间和本机单调时间，重复、乱序、未来和过期的检测不会延长有效期。

| 节点参数 `mpc.reference_progression` | 求解初始状态 | 诊断格式 |
| --- | --- | --- |
| `false`（默认） | 每轮从新鲜反馈起算 | schema 2 |
| `true`（需配套 MCU 参考控制固件） | 首帧从反馈起算，后续只继承完整写出的有效参考 | schema 3 |

YOLO26 启动文件通过 `mpc_reference_progression` 传入上述只读参数。`start_mpc_feedback.sh` 默认关闭推进，`start_servo_reference.sh` 显式请求推进。两个入口均会使用硬件。目标切换、撤销、端口重连或超过 TTL 后，规划器清除历史状态。A6 / 5A 的布局、CRC、世界 Pitch 约定和控制权重保持不变。

全量构建后在独立终端执行以下测试。先确认本机 ROS 域 117 无其他节点。测试只打开 Linux 伪终端，使用合成反馈和检测消息，核对实际 A6 字节、恢复首帧和退出码。

```bash
source tools/setup_local.sh
ROS_DOMAIN_ID=117 ROS_LOCALHOST_ONLY=1 python3 tools/test_reference_ros_pty.py
python3 tools/test_mpc_frame_tools.py
```

[伪串口测试](tools/test_reference_ros_pty.py) 默认将诊断保存在 `logs/reference-ros-pty/artifacts/`。离线回放需要连续的帧序列才能重建 TinyMPC 内部迭代状态，丢帧或从记录中间截取时可能无法逐字节重现。

## 许可证与第三方资源

当前工作区未提供统一的根目录许可证，部分包的 `package.xml` 仍有待补全的许可声明。复用或分发前请分别核对各包、[TinyMPC](third_party/TinyMPC/)、模型权重、标定数据和相机 SDK 的授权范围。

<details>
<summary>rm_auto_aim_core 第三方版权与 MIT 许可声明</summary>

### TongjiSuperPower/sp_vision_25

The PnP Yaw reprojection search, circular multi-armor target model, and
low-arc ballistic flight-time iteration are adapted from:

- Project: `TongjiSuperPower/sp_vision_25`
- Source: <https://github.com/TongjiSuperPower/sp_vision_25>
- Reference commit: `bd9f5e798fa3c6dd3b483ae6627796afb41c608d`
- Upstream files: `tasks/auto_aim/solver.cpp`,
  `tasks/auto_aim/target.cpp`, `tasks/auto_aim/aimer.cpp`,
  `tools/trajectory.cpp`

The implementation in this package was adapted for this repository's 11-state
interface, configurable armor dimensions, PnP quality diagnostics, ROS message
covariances, and A6 world-Pitch convention. It is not a direct copy of the
upstream task loop.

MIT License

Copyright (c) 2025 TongjiSuperPower

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software and associated documentation files (the "Software"), to deal
in the Software without restriction, including without limitation the rights
to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
copies of the Software, and to permit persons to whom the Software is
furnished to do so, subject to the following conditions:

The above copyright notice and this permission notice shall be included in all
copies or substantial portions of the Software.

THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
SOFTWARE.

</details>
