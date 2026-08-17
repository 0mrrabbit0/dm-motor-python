# DM Gripper SDK

面向齿轮齿条和丝杠两类平行夹爪的 Python SDK。项目统一提供位置/转矩控制、双视触觉采集、未知物体宽度下的连续恒力抓取，以及配套标定、诊断和可视化能力。当前内置驱动为达妙电机与千觉光子触觉；电机厂商、触觉厂商和机械传动分别配置，上层控制不依赖具体组合。

当前 SDK 版本为 `0.2.1`，唯一 Python 命名空间为 `dm_gripper`。

## 主要能力

- 位置、限力位置和恒转矩控制；
- 齿轮齿条/丝杠机械构型切换，标定与摩擦参数按构型校验；
- 外置、可按设备切换的夹爪标定，不再把某台电机的标定封入 wheel/`.so`；
- 触觉序列号、零偏和力标定同样作为包外设备配置管理；
- 双 Xense 触觉采集、同步、记录和回放；
- 连续变阻尼导纳控制：自由空间快速闭合、接触后恒力、物体撤走后自动继续搜索；
- 动态目标力、滑移抑制和可配置导纳参数；
- Tactile Studio 双传感器图像、力曲线、控制和诊断；
- 基础版与 `tactile-gpu` 版共享一份源码、一个版本和一个二进制 SDK。

## 支持环境

| 项目 | 已验证基线 |
| --- | --- |
| 操作系统 | Ubuntu 22.04 LTS x86_64 |
| Python | CPython 3.10 |
| 夹爪电机 | DM-J4310-2EC |
| CAN-FD | 仲裁域 1 Mbps，数据域 5 Mbps |
| 适配器 | DM-USB2FDCAN |
| 触觉传感器 | 双千觉光子触觉，XenseSDK 2.1.2 |
| GPU 推理 | ONNX Runtime GPU 1.20.0；CUDA/cuDNN 版本见锁文件 |

仓库中的 `usb_class` 是 CPython 3.10/Linux x86_64 二进制扩展。Python 3.11/3.12、Windows 和 ARM64 不在当前正式交付范围内。

## 仓库结构

```text
├── src/dm_gripper/            # 唯一 SDK 实现
│   ├── api/                   # 稳定客户 API
│   ├── application/           # 抓取、同步、记录等用例
│   ├── core/                  # 控制律、模型和错误；不依赖硬件
│   ├── hal/                   # 硬件接口、驱动与注册表
│   │   ├── interfaces/        # 厂商无关的执行器和触觉协议
│   │   ├── motor/damiao/      # 达妙电机驱动
│   │   └── tactile/xense/     # 千觉触觉驱动
│   ├── infrastructure/config/ # JSON、标定和摩擦模型持久化
│   └── runtime/               # 硬件装配和工程运行时
├── apps/tactile_studio/       # React/Tauri 桌面应用及专属后端
├── configs/                   # 配置模板和 JSON Schema
├── examples/                  # 可运行示例
├── packaging/profiles/        # basic / tactile-gpu 交付配置
├── third_party/               # 经登记的供应商依赖
├── tests/                     # 单元、契约和集成回归
└── docs/                      # API、指南、运维、架构和研究文档
```

详细的依赖方向和迁移决策见[目标架构](docs/architecture/target.md)。

## 环境部署

基础控制开发环境：

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install -e .
```

视触觉开发使用已固定的 `dm_xense` 环境：

```bash
conda activate dm_xense
python -m pip install -e '.[tactile]'
dm-gripper-check-environment
```

正式客户交付使用 `packaging/profiles/tactile-gpu.toml` 生成的一键安装包；不要求客户从源码安装。环境锁定值和 GPU 检查见[运行环境说明](docs/operations/tactile_runtime_environment.md)。

## 配置每台夹爪

标定是设备数据，不是 SDK 程序文件。最直接的使用方式是显式传入：

```python
from dm_gripper import Gripper

with Gripper(calib_path="/opt/my-robot/gripper_calibration.json") as gripper:
    print(gripper.get_state())
```

也可以设置 `DM_GRIPPER_CALIBRATION`，或者按设备建立配置目录：

```text
~/.config/dm-gripper/
├── active-device.json
└── devices/
    └── gripper-001/
        └── gripper_calibration.json
```

设置 `DM_GRIPPER_CONFIG_DIR` 可替换默认根目录；`Gripper(device_id="gripper-001")` 可显式选择设备。带 `device_id` 元数据的标定如果与请求设备不一致会被拒绝。标定必须声明 `mechanism` 为 `rack_and_pinion` 或 `lead_screw`，SDK 默认直接据此选择机构策略。

模板和格式定义位于 [`configs/examples`](configs/examples) 与 [`configs/schemas`](configs/schemas)。更换电机、机械构型或触觉传感器后只需替换对应设备配置，无需重新构建 SDK。

## 选择 HAL 驱动

默认配置使用已经验证的达妙与 Xense 驱动，现有调用无需增加参数。需要指定驱动选项时，通过公共的 `HardwareConfig` 注入，不让业务代码导入厂商实现：

```python
from dm_gripper import Gripper, HardwareConfig

hardware = HardwareConfig(
    motor_driver="damiao",
    tactile_driver="xense",
    motor_options={
        "nom_baud_hz": 1_000_000,
        "dat_baud_hz": 5_000_000,
    },
)

with Gripper(
    calib_path="gripper_calibration.json",
    hardware=hardware,
) as gripper:
    gripper.set_position(50)
```

新增电机时实现 `hal/interfaces/GripperActuatorPort`，新增触觉硬件时实现 `hal/interfaces/TactileSensorPort`，并在 `hal/registry.py` 注册对应驱动工厂即可；抓取、导纳控制和公共 `Gripper` API 不需要修改。完整边界见[源码边界与交付归属](docs/architecture/source-code-boundaries.md)。

丝杠夹爪使用同一 API。机构由标定自动选择；需要摩擦补偿时显式传入该机构辨识得到的 LuGre 模型：

```python
with Gripper(
    calib_path="lead-screw-calibration.json",
    friction_path="lead-screw-friction.json",
) as gripper:
    gripper.set_position(50)
```

摩擦模型不会自动加载；模型文件的 `mechanism` 与设备标定不一致时会直接拒绝启动。需要额外防止调用方选错构型时，可用 `HardwareConfig(mechanism=...)` 做显式一致性校验。

## 快速开始

### 位置控制

```python
from dm_gripper import Gripper

with Gripper(calib_path="gripper_calibration.json") as gripper:
    gripper.set_position(100, speed=0.8)
    if not gripper.wait_until_reached(timeout=5.0):
        raise TimeoutError("gripper did not reach the requested opening")
    print(gripper.get_state())
```

交付中的位置控制示例：

```bash
python packaging/examples/01_position_control.py
```

### 连续触觉恒力抓取

```python
from dm_gripper import Gripper

with Gripper(calib_path="gripper_calibration.json") as gripper:
    gripper.connect_tactile(
        "OG001765",
        "OG001764",
        config_path="tactile_control.json",
    )
    result = gripper.grasp_force(
        target_force_n=0.30,
        timeout_s=15.0,
        slip_control=False,
        tactile_failure_policy="release",
    )
    print(result)
```

完整示例：

```bash
python examples/10_direct_tactile_force_grasp.py \
  --left OG001765 \
  --right OG001764 \
  --config tactile_control.json \
  --force 0.30 \
  --timeout 15
```

控制律、参数单位和异常语义见[直接恒力 API 指南](docs/guides/direct_tactile_force_api.md)。

### Tactile Studio

```bash
cd apps/tactile_studio
npm install
cd ../..
PYTHONPATH=src python apps/tactile_studio/launch.py
```

Studio 是 `apps/tactile_studio` 下的独立应用，不属于 SDK examples。默认桌面模式订阅当前控制程序发布的只读触觉流，不重复占用 Xense 设备；独立采集时显式使用 `--direct`。首次机械标定在标定页面下拉选择齿轮齿条或丝杠构型，不通过启动参数指定。无硬件预览可使用 `--mock --mock-sensors 2 --inference`。详见 [Studio 指南](docs/guides/tactile_studio.md)。

## 工程命令

安装源码包后可直接使用：

```bash
dm-gripper-check-environment
```

新硬件的能力确认和小型 commissioning 流程由 Tactile Studio 承担，不进入 SDK 核心或命令行工具。

## API 查询

- [离线 API 查询网页](docs/api/index.html)
- [基础夹爪 API](docs/api/api-gripper.html)
- [视触觉恒力 API](docs/api/api-tactile.html)
- [结果、状态与错误](docs/api/api-types.html)
- [SDK 部署与交付](docs/operations/sdk_distribution.md)
- [故障排查](docs/operations/troubleshooting.md)

## 开发与验证

```bash
python -m pip install -e '.[dev]'
PYTHONPATH=src python -m pytest -q
```

架构契约测试会检查唯一 SDK 命名空间、设备配置外置和核心层依赖方向。没有硬件的回归不得打开 USB/Xense；真实设备验证应在专用台架执行。

构建与交付是两个独立步骤：

```bash
./scripts/build_sdk_wheel.sh
python packaging/assemble_delivery.py --profile basic
python packaging/assemble_delivery.py --profile tactile-gpu
```

产物名称明确区分为 `dm-gripper-sdk-<version>-basic`（无触觉）和
`dm-gripper-sdk-<version>-tactile-gpu`（双千觉 GPU 触觉）。基础版只要求机械标定；触觉版
同时要求机械标定和双触觉标定。真实设备 JSON 放入交付目录的 `configs/`，不进入 wheel。

日常功能调试不需要也不应重新打包 SDK。

## 许可证与第三方组件

项目代码采用 [MIT License](LICENSE)。`third_party/dm_device_sdk` 中的供应商 `usb_class` 二进制扩展不由本项目重新授权，其来源、校验和和许可边界见 [`third_party/dm_device_sdk/NOTICE`](third_party/dm_device_sdk/NOTICE)。
