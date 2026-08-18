# DM Gripper SDK @SDK_VERSION@（基础版）

面向齿轮齿条和丝杠平行夹爪的二进制 Python SDK，提供位置控制、限力位置控制、恒力矩控制和状态读取。本交付不包含触觉接口、XenseSDK、CUDA、ONNX Runtime 或触觉示例。

SDK 与电机标定已经解耦：wheel 和 Debian 包内不包含任何电机的 `gripper_calibration.json`。更换电机或重新标定后只需替换外部 JSON，不需要重新构建或安装 SDK。

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| CPU | x86_64 / amd64 |
| Python | CPython 3.10 |
| 适配器 | DM-USB2CAN / DM-USB2FDCAN，默认自动识别 |
| 电机通信 | USB2CAN：经典 CAN 1 Mbps；USB2FDCAN：CAN-FD 1 Mbps / 5 Mbps |
| 电机参数 | CAN ID `0x01`、反馈 ID `0x11`、MIT 模式 |

## 交付目录

```text
dm-gripper-sdk-@SDK_VERSION@-basic/
├── README.md
├── SHA256SUMS
├── configs/                 # 部署时放入机械标定，不内置设备数据
├── packages/
│   ├── dm-gripper-sdk_@SDK_VERSION@_amd64.deb
│   └── dm_gripper_sdk-@SDK_VERSION@-cp310-cp310-linux_x86_64.whl
├── examples/
│   ├── 01_position_control.py
│   ├── 02_force_limited_grip.py
│   ├── 03_monitor_state.py
│   └── 04_torque_control.py
└── docs/
    └── index.html
```

## 安装

先校验交付文件：

```bash
sha256sum -c SHA256SUMS
```

推荐通过 Debian 包安装，不需要虚拟环境：

```bash
sudo apt install ./packages/dm-gripper-sdk_@SDK_VERSION@_amd64.deb
python3 -c "import dm_gripper; print(dm_gripper.__version__)"
```

预期输出 `@SDK_VERSION@`。wheel 备用安装方式：

```bash
python3.10 -m pip install --upgrade \
  ./packages/dm_gripper_sdk-@SDK_VERSION@-cp310-cp310-linux_x86_64.whl
```

## 为电机配置标定

每套电机与夹爪都必须在 Tactile Studio 的机械标定工作区生成自己的 `gripper_calibration.json`。文件必须声明 `schema_version: 1` 和机构类型 `rack_and_pinion` 或 `lead_screw`；将它作为设备配置保存，不要写回 SDK wheel。

交付目录内运行示例时，可以把 Studio 选中的机械标定复制为稳定部署文件：

```bash
cp /path/to/calibrations/mechanical/<unique-id>.json \
  configs/gripper_calibration.json
```

`configs/` 中的文件是部署数据，可以随设备更新；`packages/` 中的 wheel 和 Debian 包不需要重新构建。

单夹爪程序推荐直接传路径：

```python
from dm_gripper import Gripper

with Gripper(calib_path="/opt/my-robot/gripper_calibration.json") as gripper:
    print(gripper.get_state())
```

也可以通过环境变量统一配置：

```bash
export DM_GRIPPER_CALIBRATION=/opt/my-robot/gripper_calibration.json
python3 my_gripper_app.py
```

未传 `calib_path` 时，SDK 按以下顺序查找：

1. `DM_GRIPPER_CALIBRATION`；
2. `~/.config/dm-gripper/gripper_calibration.json`；
3. `/etc/dm-gripper/gripper_calibration.json`。

找不到标定时 SDK 会在打开 USB 前报错，不会退回某台电机的内置标定。一个进程控制多套夹爪时，应为每个 `Gripper` 实例显式传入不同的 `calib_path`。

示例默认使用上述环境变量或标准配置路径，也可以逐次显式指定：

```bash
python3 examples/01_position_control.py \
  --calibration /path/to/new-motor/gripper_calibration.json
```

## 快速开始

```python
from dm_gripper import Gripper

with Gripper(calib_path="/etc/dm-gripper/gripper_calibration.json") as gripper:
    gripper.set_position(100, speed=0.6)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError("gripper did not reach target")
    print(gripper.get_state())
```

运行示例：

```bash
python3 examples/01_position_control.py
python3 examples/02_force_limited_grip.py
python3 examples/03_monitor_state.py
python3 examples/04_torque_control.py
```

## API 查询

```bash
xdg-open docs/index.html
```

| API | 作用 |
|---|---|
| `Gripper(..., calib_path=...)` | 加载指定设备标定并连接夹爪 |
| `set_position(percent, force_limit=None, speed=1.0)` | 百分比位置或限力位置控制 |
| `set_torque(torque)` | 恒电机转矩控制，正值闭合、负值打开 |
| `stop()` | 停止当前命令并保持当前位置 |
| `get_state()` | 获取位置、力矩、速度、模式、错误码和温度 |
| `wait_until_reached(timeout=5.0)` | 等待位置轨迹完成 |
| `calibrate(output_path=None)` | 重新标定并更新外部 JSON |
| `close()` | 禁用电机并释放 DM CAN 适配器 |

## 安全

- 新电机必须由 Studio 按当前适配器配置 CAN 模式并完成机械标定。
- USB2CAN 映射为 `/dev/ttyACM*`；运行用户必须属于 `dialout` 组。
- 首次运行时清空夹爪工作区，从较低速度和较小限力开始验证方向。
- `force_limit` 和 `set_torque` 的单位是电机转矩 Nm，不是夹持力 N。
- 不要同时运行 DMTool 和 SDK；退出程序时使用 `with Gripper()` 或显式调用 `close()`。
