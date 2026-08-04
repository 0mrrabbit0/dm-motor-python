# DM Gripper SDK 0.1.2

面向 DM4310 夹爪的二进制 Python SDK。SDK 已内置本机最新标定，使用方无需
安装虚拟环境，也不需要接触控制器源码。

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| CPU | x86_64 / amd64 |
| Python | 系统 CPython 3.10 |
| 适配器 | 达妙 USB-CANFD |
| CAN-FD | 仲裁域 1 Mbps，数据域 5 Mbps |

内置标定：闭合角 `0.0 rad`，全开角 `4.449530785 rad`，开口行程 `51.0 mm`。

`0.1.2` 会在未指定适配器序列号时，先枚举 USB `34b7:6877` 并读取真实
序列号，再将它传给供应商驱动。请勿继续分发之前的版本。

## 目录

```text
dm-gripper-sdk-0.1.2/
├── README.md
├── SHA256SUMS
├── packages/
│   ├── dm-gripper-sdk_0.1.2_amd64.deb
│   └── dm_gripper_sdk-0.1.2-cp310-cp310-linux_x86_64.whl
├── examples/
│   ├── 01_position_control.py
│   ├── 02_force_limited_grip.py
│   ├── 03_monitor_state.py
│   └── 04_torque_control.py
└── docs/
    ├── index.html
    └── assets/
```

## 1. 校验安装包

进入本目录后执行：

```bash
sha256sum -c SHA256SUMS
```

两项都显示 `OK` 后再安装。

## 2. 安装（推荐，无需虚拟环境）

```bash
sudo apt install ./packages/dm-gripper-sdk_0.1.2_amd64.deb
```

系统会安装 `python3-usb` 和 `libusb-1.0-0` 依赖。验证 SDK：

```bash
python3 -c "import dm_gripper; print(dm_gripper.__version__)"
```

预期输出：`0.1.2`。

卸载：

```bash
sudo apt remove dm-gripper-sdk
```

### wheel 备用安装方式

仅当使用方已经有自己的 CPython 3.10 环境时使用：

```bash
python3.10 -m pip install --upgrade ./packages/dm_gripper_sdk-0.1.2-cp310-cp310-linux_x86_64.whl
```

## 3. 连接硬件

1. 夹爪断电时检查 CAN_H、CAN_L、GND 和终端电阻。
2. 连接达妙 USB-CANFD 适配器。
3. 给电机上电。
4. 确认没有其他程序或 DMTool 同时占用适配器。
5. 运行位置控制示例。

如果普通用户无法打开 USB 设备，需要由系统管理员配置对应的 udev 规则；不要
长期使用 root 运行机器人业务程序。

## 4. 最小示例

```python
from dm_gripper import Gripper

with Gripper() as gripper:
    gripper.set_position(100, speed=1.0)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError("夹爪未在 5 秒内到达目标")
    print(gripper.get_state())
```

运行随包示例：

```bash
python3 examples/01_position_control.py
python3 examples/02_force_limited_grip.py
python3 examples/03_monitor_state.py
python3 examples/04_torque_control.py
```

## 5. 公开 API

| API | 作用 |
|---|---|
| `Gripper(...)` | 连接适配器、加载标定并使能电机 |
| `set_position(percent, force_limit=None, speed=1.0)` | 百分比位置或限力位置控制 |
| `set_torque(torque)` | 恒力矩控制，正值为闭合方向 |
| `stop()` | 停止当前命令并保持当前位置 |
| `get_state()` | 获取位置、力矩、速度、模式、错误码和温度 |
| `wait_until_reached(timeout=5.0)` | 等待位置轨迹完成 |
| `close()` | 禁用电机并关闭 USB-CANFD 连接 |

完整参数、返回值、示例和错误排查见离线文档：

```bash
xdg-open docs/index.html
```

也可以在文件管理器中直接双击 `docs/index.html`。

## 6. 状态字段

`get_state()` 返回字典：

```python
{
    "position": 50.0,
    "torque": 0.123,
    "velocity": 0.0,
    "mode": "position",
    "is_moving": False,
    "error": 1,
    "temperature": 32
}
```

以上数值仅用于解释字段格式，不代表设备实时读数。

## 7. 常见问题

### `ModuleNotFoundError: dm_gripper`

```bash
python3 --version
dpkg -s dm-gripper-sdk
```

确认系统为 Ubuntu 22.04，并使用系统 Python 3.10。

### 找不到 USB-CANFD 适配器

检查物理连接、USB 权限，并确保 DMTool 或其他控制进程已经退出。

### `error` 不是 1

立即停止下发运动命令，检查供电、电机温度、CAN 接线和适配器状态。不要通过不断
重试来绕过电机保护。

### 百分比方向或行程不正确

本交付包绑定了指定夹爪的标定。不同机械结构、丝杠方向或电机安装方向不能直接
复用该标定，需要由 SDK 提供方重新生成对应版本。

## 8. 安全注意事项

- 首次运行时保持夹爪工作区无人、无易碎物体。
- 首次限力夹取从 `0.3 Nm` 开始逐步验证。
- 恒力矩模式必须设置短运行时间，并确保 `finally` 中调用 `stop()`。
- 发生异常后先断开命令并检查硬件，不要连续重新使能。
- `close()` 或 `with Gripper()` 上下文用于确保程序退出时禁用电机。
