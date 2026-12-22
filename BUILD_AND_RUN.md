# 构建与运行指令

## 1. 进入工作区

```bash
cd /path/to/rm_vision_mpc/rm_vision
```

所有命令都以工作区内 `tools/` 下的脚本为入口，不依赖调用时的当前目录。

## 2. 首次安装依赖

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro humble -r -y

bash tools/install_openvino.sh
bash tools/build_opencv_dnn.sh
```

## 3. Debug 构建

项目当前统一使用 `Debug`：

```bash
./tools/build_debug.sh
```

只构建通信和控制相关包：

```bash
./tools/run_logged.sh --label build-control -- \
  bash -lc '
    source tools/setup_local.sh
    exec colcon --log-base "$RM_VISION_RUN_DIR/artifacts/colcon-log-control" \
      build --packages-up-to rm_serial_driver --symlink-install \
      --cmake-args -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Debug
  '
```

确认构建类型：

```bash
grep '^CMAKE_BUILD_TYPE' build/*/CMakeCache.txt
```

## 4. 加载运行环境

交互终端运行：

```bash
source tools/setup_local.sh
```

通过 `tools/run_logged.sh` 运行时会自动加载同一环境。

## 5. 启动视觉管线

当前 YOLO26 CPU + 海康相机 + 跟踪器 + 串口控制：

```bash
./tools/run_vision_debug.sh
```

无硬件模式：

```bash
./tools/run_logged.sh --label no-hardware -- \
  ros2 launch rm_vision_bringup no_hardware.launch.py
```

传统 CV / TensorRT 路径：

```bash
./tools/run_logged.sh --label vision-classic -- \
  ros2 launch rm_vision_bringup vision_bringup.launch.py
```

MPC 反馈联调入口：

```bash
./tools/start_mpc_feedback.sh
```

视线模式入口：

```bash
./tools/start_mpc_los.sh
```

Yaw 诊断入口：

```bash
./tools/start_yaw_diagnostics.sh
```

## 6. 手动运行其他命令

所有手动启动、测试、录制和分析命令都使用统一入口：

```bash
./tools/run_logged.sh --label <任务名> -- <完整命令>
```

示例：

```bash
./tools/run_logged.sh --label topic-rate -- ros2 topic hz /image_raw
./tools/run_logged.sh --label camera-monitor -- \
  python3 tools/camera_monitor.py --port 8080
./tools/run_logged.sh --label pnp-record -- \
  ./tools/record_pnp_diagnostics.sh
```

需要把本次运行的额外结果放入本次日志包时，使用环境变量
`RM_VISION_RUN_DIR`：

```bash
./tools/run_logged.sh --label capture -- bash -lc \
  'python3 tools/record_mpc_frames.py --duration 30 \
   --output "$RM_VISION_RUN_DIR/artifacts/frames.jsonl"'
```

## 7. 运行测试

接口与控制契约测试：

```bash
./tools/run_logged.sh --label contract-test -- \
  python3 tools/test_world_contract.py
```

架构依赖检查：

```bash
./tools/run_logged.sh --label architecture-check -- \
  python3 tools/check_architecture.py --verbose
```

运行已构建包的实际功能测试：

```bash
./tools/run_logged.sh --label ctest -- bash -lc '
  source tools/setup_local.sh
  for package in rm_auto_aim_core armor_tracker yolo26_dnn_detector \
    armor_detector rm_serial_driver io_context serial_driver udp_driver; do
    ctest --test-dir "build/$package" --output-on-failure \
      -E "^(copyright|cppcheck|cpplint|uncrustify|clang_format|flake8|pep257|lint_cmake|xmllint)$"
  done
'
```

## 8. 日志与运行结果

每次通过 `tools/run_logged.sh` 或自动接入它的脚本运行，都会生成：

```text
logs/
├── runs/
│   └── <时间戳>_<任务名>_<PID>/
│       ├── command.txt
│       ├── console.log
│       ├── metadata.txt
│       ├── result.json
│       ├── artifacts/
│       ├── ros/
│       └── ros_home/
├── archives/
│   └── <时间戳>_<任务名>_<PID>.tar.gz
├── latest-run -> ...
└── latest-archive.tar.gz -> ...
```

查看最近一次运行：

```bash
ls -l logs/latest-run
sed -n '1,200p' logs/latest-run/console.log
cat logs/latest-run/result.json
```

查看或解包最近一次的完整日志包：

```bash
tar -tzf logs/latest-archive.tar.gz
mkdir -p /tmp/rm-vision-log
tar -xzf logs/latest-archive.tar.gz -C /tmp/rm-vision-log
```

列出所有历史运行包：

```bash
ls -1 logs/archives/*.tar.gz
```

修改日志根目录：

```bash
RM_VISION_LOG_ROOT=/path/to/log-root ./tools/run_vision_debug.sh
```

## 9. 停止运行

前台运行使用 `Ctrl+C`。停止 systemd 服务：

```bash
sudo systemctl stop rm_vision
```

查看服务当前日志包：

```bash
ls -l logs/latest-run
sudo journalctl -u rm_vision -n 100 --no-pager
```

## 10. systemd 安装

```bash
sudo cp tools/rm_vision.service /etc/systemd/system/rm_vision.service
sudo systemctl daemon-reload
sudo systemctl enable --now rm_vision
sudo systemctl status rm_vision
```

重启和禁用：

```bash
sudo systemctl restart rm_vision
sudo systemctl disable --now rm_vision
```
