# 项目架构

本项目以 ROS 话题、消息包、纯算法库和资源包作为 seam 分隔功能。重构目标是让
相机、检测、跟踪、瞄准参考、MPC、串口协议、反馈估计和诊断能够分别修改与
验证；它不是把互相依赖的数学步骤强行拆散。

## 分层与依赖方向

```text
interfaces  <──────────────┐
models      <────────────┐ │
                         │ │
perception ──────────────┴─┤
                           │
tracking ──────────────────┤
                           ▼
control ─── transport ── bringup

description ──────────────> bringup
```

允许的源码域依赖：

| 域 | 允许依赖的其他域 | 禁止依赖 |
|---|---|---|
| `interfaces` | 无业务域 | 感知、跟踪、控制实现 |
| `models` | 无业务域 | 所有代码域 |
| `perception` | `interfaces`、`models` | 跟踪、控制 |
| `tracking` | `interfaces`、同域纯算法 | 相机、检测器、串口实现 |
| `control` | `interfaces`、`transport`、同域纯算法 | 相机、检测器、跟踪器实现 |
| `transport` | 同域传输包 | 视觉业务 |
| `description` | 无业务域 | 视觉业务 |
| `bringup` | 所有运行域 | 不承载业务实现 |

控制包通过 `/tracker/target` 和 `/detector/armors` 消息消费上游输出，不包含
检测器或跟踪器头文件。感知包也不反向依赖跟踪器或串口。

## 目录

```text
src/
├── interfaces/
│   └── auto_aim_interfaces/       ROS 消息与公共图像校验接口
├── models/
│   └── rm_vision_models/          模型、标签资源，不含运行代码
├── perception/
│   ├── hik_camera/                相机采集与 CameraInfo
│   ├── armor_detector/            传统 CV / TensorRT 检测路径
│   └── yolo26_dnn_detector/       YOLO26 推理、预处理和 PnP 几何
├── tracking/
│   ├── rm_auto_aim_core/          无 ROS 的 PnP、目标估计和弹道算法
│   └── armor_tracker/             ROS/TF 适配、跟踪节点与可视化
├── control/
│   └── rm_serial_driver/
│       ├── aiming/                瞄准参考与参考保护
│       ├── feedback/              电控反馈估计
│       ├── gating/                目标新鲜度与连续性门控
│       ├── mpc/                   MPC 求解
│       ├── protocol/              CRC、A6/5A 报文与世界坐标契约
│       ├── diagnostics/           MPC 帧诊断
│       └── ros/                   ROS 话题、串口和 TF 编排
├── transport/                     ASIO、串口和可选 UDP 传输
├── description/                   云台 URDF
└── bringup/                       launch 与统一参数
```

`third_party/TinyMPC` 是仓库内的最小运行依赖，保留上游源码、Eigen 和许可证；
不再要求从工作区外的 `vendor/` 查找。

## 模块接口

### 感知

输入是 `/image_raw` 和 `/camera_info`，输出是 `Armors`、`YoloBoxes` 和
`PnpCandidates`。模型路径默认来自 `rm_vision_models`；检测器之间不通过
安装目录互相借用资源。

修改 YOLO26 后应运行预处理、图像边界和 PnP 过滤测试。传统 CV 或 TensorRT
路径可独立修改，不应改动跟踪器或控制包。

### 跟踪

`rm_auto_aim_core` 只接收普通 C++ 类型并返回目标状态，不依赖 ROS。`armor_tracker`
负责 TF 变换、ROS 消息、重置服务和可视化。跟踪算法变化应先在 core 测试中
验证，再进入 ROS 节点回归。

### 控制

`rm_serial_driver` 的 ROS seam 仍是既有节点、话题、A6/5A 帧和参数。内部按
aiming、feedback、gating、mpc、protocol、diagnostics 分开：

- 修改 MPC：只改 `mpc/`，运行 MPC 与轨迹契约测试。
- 修改反馈原点：只改 `feedback/`，运行反馈原点测试。
- 修改过滤/保持：只改 `gating/`，运行对应 guard 测试。
- 修改报文：只改 `protocol/`，必须运行 `tools/test_world_contract.py`。
- 修改 ROS 发布或串口生命周期：只改 `ros/`，运行串口包构建及诊断回归。

### 资源

`rm_vision_models` 只包含安装资源。模型和标签调整不会触发算法源码重写；
消费包通过 `package.xml` 显式声明该依赖。

## 约束与验证

`tools/check_architecture.py` 会检查：

1. 每个 ROS 包位于 `src/<domain>/<package>`；
2. 包依赖不跨过禁止的层；
3. `get_package_share_directory()` 引用的本地包已在 `package.xml` 声明；
4. `rm_auto_aim_core` 保持无 ROS 依赖；
5. `rm_vision_models` 不包含代码。

修改接口后运行：

```bash
python3 tools/check_architecture.py --verbose
python3 tools/test_world_contract.py
source tools/setup_local.sh
colcon build --symlink-install --cmake-args -DBUILD_TESTING=ON
```

依赖方向、主机测试和话题契约只能证明代码边界与数据契约。相机、电机、A6
执行和实车闭环仍必须按项目文档单独验收。
