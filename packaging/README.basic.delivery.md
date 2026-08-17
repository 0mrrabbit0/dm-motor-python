# DM Gripper SDK 0.1.5（基础版）

面向 DM-J4310 齿轮齿条平行夹爪的二进制 Python SDK，提供位置控制、限力位置控制、恒力矩控制和状态读取。本交付不包含触觉接口、XenseSDK、CUDA、ONNX Runtime 或触觉示例。

SDK 与电机标定已经解耦：wheel 和 Debian 包内不包含任何电机的 `gripper_calibration.json`。更换电机或重新标定后只需替换外部 JSON，不需要重新构建或安装 SDK。

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| CPU | x86_64 / amd64 |
| Python | CPython 3.10 |
| 适配器 | DM-USB2FDCAN |
| 电机通信 | CAN-FD：仲裁域 1 Mbps，数据域 5 Mbps |
| 电机参数 | CAN ID `0x01`、反馈 ID `0x11`、MIT 模式 |

## 交付目录

```text
dm-gripper-sdk-0.1.5-basic/
├── README.md
├── SHA256SUMS
├── packages/
│   ├── dm-gripper-sdk_0.1.5_amd64.deb
│   └── dm_gripper_sdk-0.1.5-cp310-cp310-linux_x86_64.whl
├── configs/
│   ├── README.md
│   └── gripper_calibration.json
├── examples/
│   ├── 01_position_control.py
│   ├── 02_force_limited_grip.py
│   ├── 03_monitor_state.py
│   ├── 04_torque_control.py
│   └── 05_keyboard_position_control.py
└── docs/
    └── index.html
```

## 安装

先校验交付文件：

```bash
sha256sum -c SHA256SUMS
```

`configs/gripper_calibration.json` 是可更换的设备数据，刻意不写入固定的
`SHA256SUMS`；校验覆盖 SDK 安装包、文档和示例。

推荐通过 Debian 包安装，不需要虚拟环境：

```bash
sudo apt install ./packages/dm-gripper-sdk_0.1.5_amd64.deb
python3 -c "import dm_gripper; print(dm_gripper.__version__)"
```

预期输出 `0.1.5`。wheel 备用安装方式：

```bash
python3.10 -m pip install --upgrade \
  ./packages/dm_gripper_sdk-0.1.5-cp310-cp310-linux_x86_64.whl
```

## 为电机配置标定

每套电机与夹爪完成 `gripper_demo.py` 选项 9 后都会生成自己的 `gripper_calibration.json`。将它作为设备配置保存，不要写回 SDK wheel。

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

交付目录中的示例默认读取 `configs/gripper_calibration.json`。换电机后可直接替换此文件，或者使用：

```bash
python3 examples/01_position_control.py \
  --calibration /path/to/new-motor/gripper_calibration.json
```

## 快速开始

```python
from dm_gripper import Gripper

with Gripper(calib_path="configs/gripper_calibration.json") as gripper:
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
python3 examples/05_keyboard_position_control.py
```

键盘示例使用 `o` 打开、`c` 闭合、`s` 停止、`p` 查看状态、`q` 退出。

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
| `close()` | 禁用电机并释放 USB-CANFD |

## 安全

- 新电机必须先配置 CAN-FD `1M/5M` 并完成机械标定。
- 首次运行时清空夹爪工作区，从较低速度和较小限力开始验证方向。
- `force_limit` 和 `set_torque` 的单位是电机转矩 Nm，不是夹持力 N。
- 不要同时运行 DMTool 和 SDK；退出程序时使用 `with Gripper()` 或显式调用 `close()`。
