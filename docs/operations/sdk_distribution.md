# DM4310 夹爪二进制 SDK

## 交付形式

SDK 以 Python wheel 交付，业务实现被编译为 CPython 扩展 `.so`，不包含
核心控制业务源码。当前 0.2.1 构建目标为：

- Linux x86_64
- CPython 3.10
- 达妙 USB-CANFD 适配器
- CAN-FD 1 Mbps / 5 Mbps

wheel 不再内置任何夹爪标定。每套电机/夹爪使用独立的外部配置：

```json
{
  "angle_close": 0.0,
  "angle_open": 7.780956740672924,
  "stroke_mm": null
}
```

调用时通过 `Gripper(calib_path="...")` 或环境变量
`DM_GRIPPER_CALIBRATION` 选择配置。`angle_open` 是标定得到的机械硬限位；
正常开合命令会在该限位内侧保留 `0.02 rad` 软件安全边界。更换电机只替换
JSON，不重新构建 SDK。

## 构建

```bash
.venv/bin/python -m pip install "Cython>=3,<4" "wheel>=0.40"
./scripts/build_sdk_wheel.sh
```

产物位于：

- `dist/sdk/dm-gripper-sdk_0.2.1_amd64.deb`：Ubuntu 22.04 基础夹爪运行时
- `dist/sdk/dm_gripper_sdk-0.2.1-*.whl`：用于统一的 Python 3.10 环境

## 接收方安装（无需虚拟环境）

Ubuntu 22.04 x86_64 使用方只需安装 `.deb`：

```bash
sudo apt install ./dm-gripper-sdk_0.2.1_amd64.deb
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
python -m pip install 'dm_gripper_sdk-0.2.1-*.whl[tactile]'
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

正式视触觉力控 API（不需要物体宽度或目标开口）：

- `connect_tactile(left_serial, right_serial, config_path=...)`
- `grasp_force(target_force_n, slip_control=False, timeout_s=15.0, ...)`
- `set_grasp_force(target_force_n)`
- `get_force_state()`
- `release_force(open_to_pct=100, max_open_speed_pct_s=60)`
- `stop_tactile()` / `disconnect_tactile()`

旧的实验性触觉力位融合 API：

- `connect_tactile(left_serial, right_serial, config_path=...)`
- `grasp_tactile(target_opening_pct, target_force_n, max_force_n, ...)`
- `set_grasp_force(target_force_n)`
- `get_tactile_state()`
- `release_tactile(open_to_pct=100, max_open_speed_pct_s=60)`
- `stop_tactile()` / `disconnect_tactile()`

千觉推理依赖和 CUDA/cuDNN 基线见
[`tactile_runtime_environment.md`](tactile_runtime_environment.md)，参数与安全语义见
[`tactile_force_position_api.md`](../guides/tactile_force_position_api.md)。Debian 包只负责基础 DM
运行时；视触觉部署应使用项目提供的统一锁文件安装 Xense 依赖。

首次使用触觉闭环前，通过 `examples/tactile_force_calibration.py` 完成千觉无接触校准和
零偏采集，生成序列号绑定的配置。普通初始化无需外部已知载荷；法向响应自检通过可选的
`--response-test` 开启，只有需要可溯源绝对力精度时才传入 `--known-force`。工具只打开
Xense 设备，不连接或驱动 DM 电机。

R0 齿轮齿条辨识现在只用于机构能力审计和选择固定电机力矩限幅，不再控制连续导纳接口
能否运行。Xense 自标定完成且序列号匹配后即可使用
`examples/10_direct_tactile_force_grasp.py`。

直接力控 API 参数、结果、状态和配置字段见
[`direct_tactile_force_api.md`](../guides/direct_tactile_force_api.md)。

## ABI 限制

`.so` 与 Python ABI 和 CPU 架构绑定。当前 wheel 不能用于 Python 3.11、ARM64、
Windows，也不是可被纯 C/C++ 直接链接的 C ABI 库。若调用方需要 C/C++，应另行
提供带不透明句柄和错误码的 `libdm_gripper.so` 接口。
