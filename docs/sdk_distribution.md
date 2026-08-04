# DM4310 夹爪二进制 SDK

## 交付形式

SDK 以 Python wheel 交付，业务实现被编译为 CPython 扩展 `.so`，不包含
`gripper.py`、`sdk.py`、`lugre.py` 等业务源码。当前构建目标为：

- Linux x86_64
- CPython 3.10
- 达妙 USB-CANFD 适配器
- CAN-FD 1 Mbps / 5 Mbps

wheel 内置当前夹爪标定：

```json
{
  "angle_close": 0.0,
  "angle_open": 4.449530785076677,
  "stroke_mm": 51.0
}
```

## 构建

```bash
.venv/bin/python -m pip install "Cython>=3,<4" "wheel>=0.40"
./scripts/build_sdk_wheel.sh
```

产物位于：

- `dist/sdk/dm-gripper-sdk_0.1.2_amd64.deb`：推荐给 Ubuntu 22.04 使用方
- `dist/sdk/dm_gripper_sdk-0.1.2-*.whl`：用于自定义 Python 3.10 环境

## 接收方安装（无需虚拟环境）

Ubuntu 22.04 x86_64 使用方只需安装 `.deb`：

```bash
sudo apt install ./dm-gripper-sdk_0.1.2_amd64.deb
```

系统会自动安装 `python3-usb`、`libusb-1.0-0` 等依赖。安装后直接使用系统
Python：

```bash
python3 -c "from dm_gripper import Gripper; print(Gripper)"
```

卸载：

```bash
sudo apt remove dm-gripper-sdk
```

## wheel 安装

接收方需要 Linux x86_64 和 CPython 3.10：

```bash
sudo apt install libusb-1.0-0
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install dm_gripper_sdk-0.1.2-*.whl
```

用户需要具备 USB 设备访问权限；若普通用户无法打开适配器，应安装相应
udev 规则或临时使用具备权限的账户运行。

## API 示例

```python
from dm_gripper import Gripper

with Gripper(adapter_sn=None) as gripper:
    gripper.set_position(100, speed=1.0)     # 全开
    gripper.wait_until_reached(timeout=5.0)

    gripper.set_position(50, speed=0.5)      # 移动到 50%
    gripper.wait_until_reached(timeout=5.0)

    gripper.set_position(0, force_limit=1.0) # 1 Nm 限力闭合
    print(gripper.get_state())

    gripper.stop()
```

公开 API：

- `Gripper(...)`
- `set_position(percent, force_limit=None, speed=1.0)`
- `set_torque(torque)`
- `stop()`
- `get_state()`
- `wait_until_reached(timeout=5.0)`
- `close()`

## ABI 限制

`.so` 与 Python ABI 和 CPU 架构绑定。当前 wheel 不能用于 Python 3.11、ARM64、
Windows，也不是可被纯 C/C++ 直接链接的 C ABI 库。若调用方需要 C/C++，应另行
提供带不透明句柄和错误码的 `libdm_gripper.so` 接口。
