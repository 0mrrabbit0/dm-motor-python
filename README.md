# DM Gripper SDK

面向齿轮齿条与丝杠平行夹爪的控制 SDK，提供机械标定、位置与转矩控制、双视触觉采集、连续恒力抓取和桌面调试工具。

![SDK Version](https://img.shields.io/badge/SDK-0.2.1-65743c?style=flat-square)
![Python](https://img.shields.io/badge/Python-3.10.12-3776ab?style=flat-square&logo=python&logoColor=white)
![Platform](https://img.shields.io/badge/Platform-Ubuntu%2022.04-e95420?style=flat-square&logo=ubuntu&logoColor=white)
![Architecture](https://img.shields.io/badge/Architecture-x86__64-555555?style=flat-square)
![License](https://img.shields.io/badge/License-MIT-8a8a8a?style=flat-square)

当前 SDK 版本为 `0.2.1`，唯一公共 Python 命名空间为 `dm_gripper`。设备标定保存在 SDK 包外，更换电机、机械构型或触觉传感器后无需重新构建 SDK。

## 功能特性

- 位置控制、限力位置控制、恒转矩控制与实时状态读取；
- 齿轮齿条和丝杠两类平行夹爪，机构类型由设备标定选择；
- 达妙 DM-J4310-2EC、DM-USB2CAN 与 DM-USB2FDCAN 驱动；
- 双千觉光子触觉传感器采集、同步、标定、记录与回放；
- 未知物体宽度下的连续变阻尼导纳控制；
- 动态目标力、柔顺回退、接触丢失后重新搜索与滑移抑制；
- Tactile Studio 机械标定、双触觉标定、控制、曲线与系统诊断；
- `basic` 与 `tactile-gpu` 两种正式交付规格，共用同一套 SDK 源码。

## 技术架构

| 层级 | 目录 | 职责 |
| --- | --- | --- |
| 公共 API | `src/dm_gripper/api` | 稳定的客户入口、配置对象、结果与异常 |
| 应用层 | `src/dm_gripper/application` | 抓取、同步、记录和触觉标定用例 |
| 核心层 | `src/dm_gripper/core` | 控制律、运动学、机构模型和领域错误 |
| 硬件抽象层 | `src/dm_gripper/hal` | 厂商无关接口、驱动注册与硬件实现 |
| 基础设施层 | `src/dm_gripper/infrastructure` | JSON、设备标定和摩擦模型持久化 |
| 运行时 | `src/dm_gripper/runtime` | 设备装配、资源生命周期和维护入口 |
| 桌面应用 | `apps/tactile_studio` | React、Tauri 与 Python 硬件后端 |

上层控制只依赖 HAL 接口。后续接入其他电机、CAN 适配器或触觉传感器时，应在 HAL 中增加驱动并完成注册，不把厂商实现泄漏到公共 API。

## 支持环境

| 项目 | 正式支持范围 |
| --- | --- |
| 操作系统 | Ubuntu 22.04 LTS x86_64 |
| Python | CPython 3.10.12 |
| glibc | 2.35；最低兼容基线 2.31 |
| 夹爪机构 | 齿轮齿条 / 丝杠平行夹爪 |
| 电机 | DM-J4310-2EC |
| 适配器 | DM-USB2CAN / DM-USB2FDCAN，默认自动识别 |
| CAN 总线 | USB2CAN：经典 CAN 1 Mbps；USB2FDCAN：仲裁域 1 Mbps、数据域 5 Mbps |
| 触觉传感器 | 双千觉光子触觉，XenseSDK 2.1.2 |
| GPU 推理 | ONNX Runtime GPU 1.20.0、CUDA Toolkit 12.9.0、cuDNN 9.14.0.64 |
| 已验证 GPU | NVIDIA GeForce RTX 4090 24 GB；客户机最低显存 8 GiB |
| NVIDIA 驱动 | 580.159.03 或更新版本 |

USB2CAN 使用 Linux CDC ACM 串口 `/dev/ttyACM*` 和 921600 baud；USB2FDCAN 使用交付包中的 `usb_class` CPython 3.10/Linux x86_64 二进制扩展。Python 3.11/3.12、Windows、ARM64 和未登记的电机型号不属于当前正式支持范围。

## 环境部署

根据实际用途选择一种部署路径：

| 目标 | 部署方式 | 是否需要 Conda / GPU |
| --- | --- | --- |
| 仅位置、转矩和状态控制 | `basic` 交付包 | 否 |
| 双视触觉与恒力抓取 | `tactile-gpu` 交付包 | 是 |
| 标定、诊断和桌面控制 | DM Tactile Studio 独立交付包 | 是，由安装器自动管理 |
| SDK、控制律和 Studio 开发 | 源码环境 | 触觉开发需要 |

### 获取源码

```bash
git clone git@github.com:0mrrabbit0/dm-motor-python.git
cd dm-motor-python
git status --short
```

### 基础 SDK：源码开发环境

安装 Ubuntu 系统依赖：

```bash
sudo apt update
sudo apt install -y \
  python3.10 \
  python3.10-dev \
  python3.10-venv \
  build-essential \
  libusb-1.0-0 \
  patchelf
```

创建独立 Python 环境并安装项目：

```bash
python3.10 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip setuptools wheel
python -m pip install -e '.[dev]'
python -m pip check
```

执行无硬件回归检查：

```bash
source .venv/bin/activate
./.ci/check.sh
```

### 基础 SDK：客户机部署

`basic` 交付包不需要虚拟环境、XenseSDK、CUDA 或 cuDNN。以下命令在解压后的交付目录中执行：

```bash
tar -xzf dm-gripper-sdk-0.2.1-basic.tar.gz
cd dm-gripper-sdk-0.2.1-basic
sha256sum -c SHA256SUMS
sudo apt update
sudo apt install -y libusb-1.0-0
sudo apt install ./packages/dm-gripper-sdk_0.2.1_amd64.deb
python3.10 -m pip show dm-gripper-sdk
```

安装当前夹爪的机械标定：

```bash
sudo install -d -m 0755 /etc/dm-gripper
sudo install -m 0644 /path/to/gripper_calibration.json \
  /etc/dm-gripper/gripper_calibration.json
```

卸载基础 SDK：

```bash
sudo apt remove dm-gripper-sdk
```

### 触觉 GPU SDK：客户机前置环境

先确认 NVIDIA 驱动和 GPU 可用。安装器不会安装或修改内核驱动：

```bash
nvidia-smi
sudo apt update
sudo apt install -y libusb-1.0-0 curl
```

客户机尚未安装 Conda 时，可安装 Miniconda：

```bash
curl -fLO https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash Miniconda3-latest-Linux-x86_64.sh
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda init bash
```

重新打开终端后，在 `tactile-gpu` 交付目录执行一键安装：

```bash
tar -xzf dm-gripper-sdk-0.2.1-tactile-gpu.tar.gz
cd dm-gripper-sdk-0.2.1-tactile-gpu
sha256sum -c SHA256SUMS
./install.sh
```

`install.sh` 必须由实际运行夹爪的普通用户执行，不要使用 `sudo`。它会创建或更新 `dm_xense`，并安装锁定的 Python 3.10.12、CUDA 12.9、cuDNN 9.14、XenseSDK 2.1.2、ONNX Runtime GPU 1.20.0 与 SDK。

安装机械标定和双触觉标定：

```bash
install -m 0644 /path/to/gripper_calibration.json \
  configs/gripper_calibration.json
install -m 0644 /path/to/tactile_control.json \
  configs/tactile_control.json
```

验证固定环境和 GPU 推理链路：

```bash
./run.sh -m dm_gripper.cli.check_environment
```

如需使用其他环境名，安装和运行时必须保持一致：

```bash
export DM_GRIPPER_ENV=dm_xense_production
./install.sh
./run.sh -m dm_gripper.cli.check_environment
```

### 触觉 GPU SDK：源码开发环境

在源码根目录创建与正式交付一致的 Conda 环境：

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda create --yes --name dm_xense \
  --override-channels \
  --channel nvidia/label/cuda-12.9.0 \
  --channel nvidia \
  --channel defaults \
  python=3.10.12 \
  pip \
  cuda-toolkit=12.9.0 \
  cudnn=9.14.0.64
conda activate dm_xense
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:$CONDA_PREFIX/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
python -m pip install --upgrade pip setuptools wheel
python -m pip install --require-hashes -r requirements/tactile-runtime.lock
python -m pip install -e '.[dev]'
python -m pip check
dm-gripper-check-environment
```

每次进入环境后都需要存在上述 `LD_LIBRARY_PATH`。正式交付的 `install.sh` 会自动安装 Conda 激活脚本，因此客户机不需要手工维护该变量。

### Tactile Studio：客户机部署

Studio 是独立桌面应用。客户机不需要源码仓库、Node.js、npm、Rust、手工激活 Conda 或设置 `PYTHONPATH`：

```bash
tar -xzf dm-tactile-studio-1.0.0.tar.gz
cd dm-tactile-studio-1.0.0
sha256sum -c SHA256SUMS
./install.sh
dm-tactile-studio
```

安装器会创建或更新 `dm_xense`、安装 DM Gripper SDK 与 GPU 运行时，并通过 Debian 包安装桌面入口、编译后的 Tauri UI 和私有 Python sidecar。标定继续保存在用户配置目录，升级应用不会覆盖设备数据。

### Tactile Studio 开发环境

Studio 基于 Tauri v2 和 Vite 7。除已经完成的 `dm_xense` 环境外，还需要 Rust、Node.js 20.19+ 和 Linux 桌面构建依赖。

安装 Ubuntu 依赖：

```bash
sudo apt update
sudo apt install -y \
  libwebkit2gtk-4.1-dev \
  build-essential \
  curl \
  wget \
  file \
  libxdo-dev \
  libssl-dev \
  libayatana-appindicator3-dev \
  librsvg2-dev \
  patchelf
```

安装 Rust 稳定工具链：

```bash
curl --proto '=https' --tlsv1.2 https://sh.rustup.rs -sSf | sh
source "$HOME/.cargo/env"
rustup default stable
rustc --version
```

通过 nvm 安装 Node.js 22 LTS：

```bash
curl -o- https://raw.githubusercontent.com/nvm-sh/nvm/v0.40.6/install.sh | bash
source "$HOME/.nvm/nvm.sh"
nvm install 22
nvm alias default 22
node --version
npm --version
```

安装前端锁定依赖并启动 Studio：

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda activate dm_xense
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:$CONDA_PREFIX/targets/x86_64-linux/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
cd apps/tactile_studio
npm ci
cd ../..
DM_TACTILE_STUDIO_PYTHON="$CONDA_PREFIX/bin/python" \
  python apps/tactile_studio/launch.py
```

构建前端与 Tauri 桌面产物：

```bash
cd apps/tactile_studio
npm run build
npm run tauri -- build
```

## 设备配置

机械标定和触觉标定都属于设备数据，不属于 SDK 二进制：

- 机械标定记录默认保存在 `~/.config/dm-gripper/calibrations/mechanical/`；
- 双触觉标定记录默认保存在 `~/.config/dm-gripper/calibrations/tactile/`；
- 每次 Studio 标定都会生成唯一文件，并维护当前活动标定；
- `mechanism` 必须明确为 `rack_and_pinion` 或 `lead_screw`；
- 更换设备时只切换对应 JSON，不重新构建 wheel、Debian 包或交付压缩包；
- 配置模板与 Schema 位于 `configs/examples` 和 `configs/schemas`。

基础 SDK 按以下优先级查找机械标定：

1. 调用方显式指定的标定路径；
2. `DM_GRIPPER_CALIBRATION` 环境变量；
3. 用户配置目录中的活动设备标定；
4. `/etc/dm-gripper/gripper_calibration.json`。

## 硬件接入流程

1. 断电检查电机、机械限位、CAN_H、CAN_L、GND 和终端电阻；
2. 将电机配置为 CAN ID `0x01`、反馈 ID `0x11` 和 MIT 模式；
3. 在 Studio 中执行“初始化新电机”：USB2CAN 自动写入经典 CAN `1 Mbps`，USB2FDCAN 自动写入 CAN-FD `1 Mbps / 5 Mbps`；
4. 连接所选 DM 适配器，再给电机上电；已经配置为 CAN-FD 的电机无法由 USB2CAN 直接恢复，需临时使用 USB2FDCAN 或达妙工具切回经典 CAN；
5. 连接左右千觉传感器，并关闭会独占 USB 或相机的其他程序；
6. 在 Studio 中完成机械标定和双触觉标定；
7. 先验证开合方向和机械限位，再从低目标力开始验证触觉恒力控制。

硬件枚举和驱动检查：

```bash
lsusb
lsusb -t
nvidia-smi
```

USB2CAN 映射为 `/dev/ttyACM*`。当前用户必须属于 `dialout` 组；新增组权限后需要注销并重新登录：

```bash
sudo usermod -aG dialout "$USER"
id
ls -l /dev/ttyACM*
```

普通用户无法访问 USB 或视频设备时，应配置正式 udev 规则和用户组权限，不要长期使用 root 运行控制程序。

## API 文档

README 只负责项目介绍与部署，不重复放置 Python 调用示例。所有 API 签名、参数、返回值、异常语义和完整示例统一维护在离线 API 文档中：

- [API 文档首页](docs/api/index.html)
- [夹爪控制 API](docs/api/api-gripper.html)
- [视触觉恒力 API](docs/api/api-tactile.html)
- [状态、结果与错误](docs/api/api-types.html)
- [配置与部署](docs/api/configuration.html)
- [完整示例](docs/api/examples.html)

在桌面环境打开离线文档：

```bash
xdg-open docs/api/index.html
```

## 项目结构

| 目录 | 内容 |
| --- | --- |
| `src/dm_gripper` | SDK 唯一实现 |
| `apps/tactile_studio` | 独立桌面应用及其专属后端 |
| `configs` | 配置模板与 JSON Schema |
| `examples` | 源码开发示例；正式使用说明以 API 文档为准 |
| `packaging` | 二进制 wheel、Debian 包和交付目录组装逻辑 |
| `requirements` | 触觉 GPU 运行环境锁文件 |
| `third_party` | 经登记的供应商二进制依赖与许可声明 |
| `tests` | 单元、契约和无硬件集成回归 |
| `docs/api` | 可离线查询的 API 网站 |

## 开发与验证

运行 Python 检查：

```bash
source .venv/bin/activate
./.ci/check.sh
```

运行 Studio 前端检查：

```bash
cd apps/tactile_studio
npm ci
npm run build
cargo check --manifest-path src-tauri/Cargo.toml
```

无硬件回归不得打开 USB、Xense 或依赖开发机上的真实标定。真实设备验证应记录设备型号、固件、适配器类型、CAN 参数、标定版本、测试条件和结果。

## 构建发布

构建唯一的 SDK wheel 与 Debian 包：

```bash
source .venv/bin/activate
python -m pip install 'Cython>=3,<4' 'wheel>=0.40' 'tomli>=2,<3'
./scripts/build_sdk_wheel.sh
```

从同一 SDK 制品组装两种交付包：

```bash
python packaging/assemble_delivery.py --profile basic
python packaging/assemble_delivery.py --profile tactile-gpu
sha256sum -c delivery/dm-gripper-sdk-0.2.1-basic.tar.gz.sha256
sha256sum -c delivery/dm-gripper-sdk-0.2.1-tactile-gpu.tar.gz.sha256
```

构建并组装独立 Studio 交付包：

```bash
./scripts/build_studio_app.sh
python packaging/assemble_studio_delivery.py
sha256sum -c delivery/dm-tactile-studio-1.0.0.tar.gz.sha256
```

日常开发和真实设备调试不需要重新打包。只有公共 SDK 代码或交付内容发生变化时才生成新制品。

## 安全说明

- 新电机必须先完成通信配置、方向检查和机械标定；
- 首次运动前清空夹爪工作区，并确保能够立即切断电机电源；
- 电机转矩单位是 `Nm`，触觉目标力单位是每指法向力 `N`，两者不能混用；
- 同一时间只能有一个进程独占 DM 适配器和 Xense 设备；
- 修改控制律、转矩上限、速度上限或触觉安全策略后必须重新进行台架验证；
- 应用退出时必须停止活动控制并释放电机、USB 和相机资源。

## 贡献规范

变更原则、验证要求和提交信息格式见 [CONTRIBUTING.md](CONTRIBUTING.md)。提交应保持单一职责，公共 API、控制行为和配置格式变化必须同步更新测试与 API 文档。

## License

项目代码采用 [MIT License](LICENSE)。`third_party/dm_device_sdk` 中的供应商 `usb_class` 二进制扩展不由本项目重新授权，其来源、校验和与许可边界见 [NOTICE](third_party/dm_device_sdk/NOTICE)。
