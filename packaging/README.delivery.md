# DM Gripper SDK 0.2.1

面向齿轮齿条和丝杠平行夹爪的正式二进制 Python SDK，提供位置、转矩、状态读取，以及双千觉光子触觉传感器驱动的未知宽度连续恒力抓取。

夹爪标定是交付包之外的设备配置，默认放在 `/etc/dm-gripper/gripper_calibration.json` 或用户 XDG 配置目录。更换电机、机构或重新标定后只需替换 JSON，不需要重新构建 SDK。一键安装器在独立的 `dm_xense` Conda 环境中统一安装 Python、CUDA、cuDNN、XenseSDK、达妙 SDK 及锁定依赖，避免系统 Python、用户级包和 GPU 动态库相互污染。触觉推理强制使用 NVIDIA GPU，不允许降级到 CPU。

## 支持环境

| 项目 | 要求 |
|---|---|
| 操作系统 | Ubuntu 22.04 LTS |
| CPU | x86_64 / amd64 |
| Python | CPython 3.10 |
| 夹爪 | 齿轮齿条 / 丝杠平行夹爪；当前内置电机驱动为 DM-J4310 |
| 适配器 | DM-USB2CAN（经典 CAN 1 Mbps）或 DM-USB2FDCAN（1 Mbps / 5 Mbps CAN-FD） |
| 触觉传感器 | 双千觉光子触觉，XenseSDK 2.1.2 |
| 已验证 GPU | NVIDIA GeForce RTX 4090 24 GB；其他型号需单独回归 |
| 最低显存 | 8 GiB |
| NVIDIA 驱动 | 580.159.03 或更新版本 |
| GPU 推理 | ONNX Runtime GPU 1.20.0、CUDA Toolkit 12.9.0、cuDNN 9.14 |

当前产物是 CPython 3.10 的 Linux 二进制扩展，不兼容 Python 3.11/3.12、ARM64 或 Windows，也不是供 C/C++ 直接链接的 C ABI。

## 交付内容

```text
dm-gripper-sdk-0.2.1-tactile-gpu/
├── README.md
├── CHANGELOG.md
├── SHA256SUMS
├── install.sh
├── run.sh
├── packages/
│   ├── dm-gripper-sdk_0.2.1_amd64.deb
│   └── dm_gripper_sdk-0.2.1-cp310-cp310-linux_x86_64.whl
├── configs/
│   ├── tactile_control.template.json
│   ├── gripper_calibration.json       # 部署时放入，不随包预置
│   └── tactile_control.json           # 部署时放入，不随包预置
├── requirements/
│   ├── tactile-runtime.lock
│   └── tactile-system.lock
├── runtime/           # Conda 激活/退出环境脚本
├── examples/
└── docs/
    └── index.html
```

交付包不包含项目源码、单元测试、台架辨识脚本、调试过程文件或 Tactile Studio 开发工程。安装器从千觉的正式 PyPI 发布包安装 XenseSDK，不修改或重新封装其内容。

完成 Studio 标定后，把当前机械标定与双触觉标定分别复制为 `configs/gripper_calibration.json` 和 `configs/tactile_control.json`。这两个文件是设备部署数据；更换设备只更新 JSON，不需要重建 wheel、Debian 包或本交付包中的 SDK 二进制。

## 安装

### 1. 校验交付文件

在本目录执行：

```bash
sha256sum -c SHA256SUMS
```

所有条目必须显示 `OK`。

### 2. 完整 SDK（推荐，一键 Conda 环境）

```bash
./install.sh
```

客户机需已安装 Miniconda 或 Anaconda。安装器会自动创建或更新 `dm_xense` 环境，并在该环境中安装：

- CPython 3.10.12；
- CUDA Toolkit 12.9.0 和 cuDNN 9.14.0.64；
- DM Gripper SDK 0.2.1；
- XenseSDK 2.1.2；
- ONNX Runtime GPU 1.20.0；
- 固定版本的 NumPy、OpenCV、PyUSB 和全部传递依赖。

安装过程需要联网下载 Conda 和 Python 包，但不需要 root 权限。安装完成后无需手工激活，直接通过交付目录中的启动器验证：

```bash
./run.sh -c "import dm_gripper, xensesdk, onnxruntime; print(dm_gripper.__version__, onnxruntime.get_available_providers())"
```

预期版本为 `0.2.1`，provider 列表必须包含 `CUDAExecutionProvider`。如果只包含 `CPUExecutionProvider`，安装不合格，不能运行正式触觉应用。

### 3. 仅安装基础夹爪（可选）

如果目标机器完全不使用千觉传感器，可以只安装体积较小的 Debian 包：

```bash
sudo apt install ./packages/dm-gripper-sdk_0.2.1_amd64.deb
python3 -c "import dm_gripper; print(dm_gripper.__version__)"
```

如果 APT 显示 `_apt ... Permission denied`，但随后正常完成安装，这是因为当前用户的
主目录不允许 `_apt` 沙箱用户穿越；APT 已回退为 root 读取本地文件，不代表安装失败。

```bash
sudo apt remove dm-gripper-sdk
```

### 4. 客户机 GPU 与 Conda 依赖

一键安装器不会修改客户机内核驱动。交付前必须满足：

1. 安装 NVIDIA 驱动 `580.159.03` 或更新版本，并确认 `nvidia-smi` 正常。
2. 安装 Miniconda 或 Anaconda，并确保当前用户有权创建环境。
3. 确保客户机能访问 NVIDIA、Anaconda 和 Python 包源。

CUDA Toolkit 12.9 和 cuDNN 9.14 由安装器放入 `dm_xense`，不再要求客户机管理员预装 `/usr/local/cuda-12.9`。以下命令用于部署验收：

```bash
nvidia-smi
./run.sh -c "import onnxruntime as ort; print(ort.get_available_providers())"
```

`./install.sh` 会验证驱动、显存、Python 包来源、CUDA/cuDNN 动态库和 ONNX Runtime CUDA provider；任一条件不满足都会停止并给出缺失项。环境名可用 `DM_GRIPPER_ENV` 覆盖，但安装和运行必须使用同一个值。

## 硬件连接

1. 断电检查 CAN_H、CAN_L、GND 与终端电阻。
2. 连接 DM-USB2CAN 或 DM-USB2FDCAN，再给电机上电；USB2CAN 用户需属于 `dialout` 组。
3. 连接左右千觉传感器。
4. 确保 DMTool、相机查看器或其他控制进程没有占用同一设备。
5. 先运行位置示例确认开合方向，再运行触觉示例。

普通用户没有 USB 权限时，应由管理员配置 udev 规则，不要长期使用 root 运行机器人业务程序。

机械标定完成后，将 Studio 生成的设备文件安装到标准位置，例如：

```bash
sudo install -Dm644 /path/to/gripper_calibration.json \
  /etc/dm-gripper/gripper_calibration.json
```

不使用系统目录时，也可设置 `DM_GRIPPER_CALIBRATION` 指向该文件。标定中的
`mechanism` 会自动选择 `rack_and_pinion` 或 `lead_screw` 机构策略。

触觉配置同样属于设备数据。使用 DM Tactile Studio 的“标定中心 → 双触觉标定”完成左右
传感器绑定、无接触基线、法向响应和释放回零验证。将 Studio 显示的当前完整配置路径作为
`connect_tactile(..., config_path=...)` 或后续触觉示例的 `--config` 参数。

## 快速开始

### 位置控制

```python
from dm_gripper import Gripper

with Gripper(calib_path="/etc/dm-gripper/gripper_calibration.json") as gripper:
    gripper.set_position(100, speed=1.0)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError("gripper did not reach target")
    print(gripper.get_state())
```

### 未知宽度连续恒力抓取

```python
from dm_gripper import Gripper

with Gripper(calib_path="/etc/dm-gripper/gripper_calibration.json") as gripper:
    gripper.connect_tactile(
        "OG001765",
        "OG001764",
        config_path="configs/tactile_control.json",
    )
    result = gripper.grasp_force(
        target_force_n=0.30,       # 每指平均法向力，N
        slip_control=True,
        timeout_s=30.0,
    )
    if not result.success:
        raise RuntimeError(result.reason)

    gripper.set_grasp_force(0.45)  # 不停止控制，在线更新目标力
    print(gripper.get_force_state())
    gripper.release_force()
```

该接口不需要物体宽度、目标开口或每次调用的 `max_force_n`。自由运动、接触、恒力保持、物体变形和突然撤走由同一条连续变阻尼导纳控制律处理。

## 示例

```bash
./run.sh examples/01_position_control.py
./run.sh examples/02_force_limited_grip.py
./run.sh examples/03_monitor_state.py
./run.sh examples/04_torque_control.py
```

视触觉示例（运行过 `./install.sh` 后直接执行）：

```bash
./run.sh examples/07_direct_tactile_force_grasp.py \
  --config configs/tactile_control.json --force 0.30

./run.sh examples/08_dynamic_force_target.py \
  --config configs/tactile_control.json --force 0.30 --step 0.05

./run.sh examples/10_admittance_configuration.py \
  --config configs/tactile_control.json --profile delicate --force 0.15
```

上述运行示例默认从已验证配置读取左右传感器序列号，无需重复传入
`--left`/`--right`。只有需要主动校验另一组命令行序列号时才使用这两个参数。

所有示例的用途、参数和推荐运行顺序见 `docs/examples.html`。

## API 查询

离线 API 网页包含全站搜索、类/方法签名、参数表、结果状态、错误码和示例：

```bash
xdg-open docs/index.html
```

也可在文件管理器中直接打开 `docs/index.html`。核心入口：

| API | 作用 |
|---|---|
| `Gripper(...)` | 连接适配器、加载标定并使能电机 |
| `set_position(percent, force_limit=None, speed=1.0)` | 位置或电机转矩限幅位置控制 |
| `set_torque(torque)` | 恒定电机转矩控制 |
| `get_state()` | 读取位置、转矩、速度和故障状态 |
| `connect_tactile(...)` | 连接并验证双 Xense 传感器 |
| `grasp_force(target_force_n, ...)` | 启动未知宽度连续恒力抓取 |
| `set_grasp_force(target_force_n)` | 在线修改活动目标力 |
| `configure_admittance(...)` / `get_admittance_config()` | 空闲时选择、覆盖并查询导纳参数 |
| `configure_slip_control(...)` / `get_slip_control_config()` | 空闲时设置并查询滑移过滤参数 |
| `get_force_state()` | 读取力、开口、速度、滑移和诊断状态 |
| `release_force(...)` | 卸载力并安全张开 |
| `stop_tactile()` / `disconnect_tactile()` | 停止控制 / 释放传感器 |

## 标定与配置

- `gripper_calibration.json` 是包外的设备配置，不会写入 SDK wheel 或交付目录。换电机或机构后由 Studio 重新生成，或通过 `Gripper(calib_path=...)` / `DM_GRIPPER_CALIBRATION` 指向对应标定。
- 标定必须包含 `schema_version: 1` 和 `mechanism`；`stroke_mm` 可为 `null`，此时百分比控制有效，但毫米开口状态不可用。
- `configs/tactile_control.template.json` 是新传感器标定起点，默认未验证，不能直接用于力控。
- 标定生成的 `configs/tactile_control.json` 绑定实际左右传感器，属于设备数据，不随 SDK 重打包。

## 常见问题

### `ImportError` 指向 `~/.local/lib/python3.10/site-packages`

仅使用 Debian 包时，系统 Python 可能加载 `~/.local` 中的旧 SDK。完整视触觉安装通过 `./run.sh` 设置 `PYTHONNOUSERSITE=1`，不会读取该目录；仅使用 Debian 包时可检查并删除旧版：

```bash
python3 -c "import dm_gripper; print(dm_gripper.__version__, dm_gripper.__file__)"
python3 -m pip uninstall -y dm-gripper-sdk
python3 -c "import dm_gripper; print(dm_gripper.__version__, dm_gripper.__file__)"
```

最终应输出 `0.2.1`，路径应为 `/usr/lib/python3/dist-packages/dm_gripper/__init__.py`。
如果调用方需要保留用户级安装，则应将它升级到 0.2.1 wheel，而不是同时保留两个版本。

### `No module named 'xensesdk'`

当前命令绕过了 `dm_xense` 环境，或者一键安装尚未完成。回到交付目录执行：

```bash
./install.sh
./run.sh -c "import dm_gripper, xensesdk; print(dm_gripper.__version__, dm_gripper.__file__)"
```

不要使用 `sudo ./install.sh`，也不要用裸 `python3` 运行视触觉示例。需要手工激活时使用 `conda activate dm_xense`；默认直接使用 `./run.sh`。

### 找不到 DM USB2CAN / USB2FDCAN

检查 USB 线、供电、设备权限和其他占用进程。不要在 DMTool 打开适配器时运行 SDK。

### 传感器序列号与配置不符

`--left`、`--right` 必须与 `tactile_control.json` 的左右序列号完全一致；调换安装位置后需要更新或重新生成配置。

### Ctrl+C 退出

正式示例在 Xense 初始化后恢复 Python 的 SIGINT 处理。业务程序仍应使用 `with Gripper()`，并在自己的退出路径停止活动的触觉控制。

## 安全

- 首次运行保持夹爪工作区无人、无易碎物体，并确保急停可用。
- 新物体从较低目标力开始验证，再逐步提高到任务需要值。
- `force_limit` 和 `set_torque` 使用电机转矩 Nm，不等同于触觉法向力 N。
- 发生传感器、同步或电机故障后先停止控制并检查硬件，不要通过无限重试绕过保护。
- 生产应用优先使用默认 `tactile_failure_policy="release"`。
