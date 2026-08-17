# DM Gripper SDK

面向 DM-J4310 齿轮齿条平行夹爪的 Python SDK。项目统一提供位置/转矩控制、双千觉光子触觉采集、未知物体宽度下的连续恒力抓取，以及配套标定、辨识和可视化工具。

当前 SDK 版本为 `0.2.1`。客户公共入口统一为 `dm_gripper`；`dm_motor` 和 `dm_tactile` 仅作为现有程序的兼容命名空间保留。

## 主要能力

- 位置、限力位置和恒转矩控制；
- 外置、可按设备切换的夹爪标定，不再把某台电机的标定封入 wheel/`.so`；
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
│   ├── domain/                # 控制律、模型和错误；不依赖硬件
│   ├── application/           # 抓取、同步、记录等用例
│   ├── ports/                 # 电机和触觉协议
│   ├── adapters/              # 达妙、Xense 和 JSON 配置适配器
│   └── runtime/               # 硬件装配和工程运行时
├── src/dm_motor/              # 旧电机命名空间兼容层
├── src/dm_tactile/            # 旧触觉命名空间兼容层
├── apps/tactile_studio/       # React/Tauri 桌面应用及专属后端
├── configs/                   # 配置模板和 JSON Schema
├── examples/                  # 可运行示例
├── packaging/profiles/        # basic / tactile-gpu / studio 交付配置
├── third_party/               # 经登记的供应商依赖
├── tools/dev/                 # 不进入客户交付的开发工具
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
python scripts/check_tactile_environment.py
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

设置 `DM_GRIPPER_CONFIG_DIR` 可替换默认根目录；`Gripper(device_id="gripper-001")` 可显式选择设备。带 `device_id` 元数据的标定如果与请求设备不一致会被拒绝。旧版无身份字段的标定仍保持兼容。

模板和格式定义位于 [`configs/examples`](configs/examples) 与 [`configs/schemas`](configs/schemas)。更换电机后只需替换或新增设备标定，无需重新构建 SDK。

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

键盘位置控制示例：

```bash
python examples/05_keyboard_position_control.py \
  --calibration gripper_calibration.json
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
PYTHONPATH=src python examples/07_tactile_viewer.py
```

默认桌面模式订阅当前控制程序发布的只读触觉流，不重复占用 Xense 设备；独立采集时显式使用 `--direct`。无硬件预览可使用 `--mock --mock-sensors 2 --inference`。详见 [Studio 指南](docs/guides/tactile_studio.md)。

## 工程命令

安装源码包后可直接使用：

```bash
dm-gripper-check-environment
dm-gripper-identify-r0 --help
```

仓库内的兼容启动脚本仍可运行：

```bash
python scripts/check_tactile_environment.py
python scripts/identify_rack_pinion_r0.py --help
```

R0 是可选的机构能力辨识，不是连续力控的运行门禁。操作流程见 [R0 辨识说明](docs/operations/r0_self_identification.md)。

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

架构契约测试会检查公共 facade、兼容命名空间、设备配置外置和核心层依赖方向。没有硬件的回归不得打开 USB/Xense；真实设备验证应在专用台架执行。

构建与交付是两个独立步骤：

```bash
./scripts/build_sdk_wheel.sh
python packaging/assemble_delivery.py --profile basic
python packaging/assemble_delivery.py --profile tactile-gpu
```

日常功能调试不需要也不应重新打包 SDK。

## 许可证与第三方组件

项目代码采用 [MIT License](LICENSE)。`third_party/dm_device_sdk` 中的供应商头文件和二进制不由本项目重新授权，其来源、校验和和许可边界见 [`third_party/dm_device_sdk/NOTICE`](third_party/dm_device_sdk/NOTICE)。
