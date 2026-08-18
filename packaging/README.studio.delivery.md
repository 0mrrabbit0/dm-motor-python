# DM Tactile Studio

面向 DM 平行夹爪和双千觉光子触觉传感器的桌面标定、诊断与控制应用。

![Studio Version](https://img.shields.io/badge/Studio-@STUDIO_VERSION@-65743c?style=flat-square)
![SDK Version](https://img.shields.io/badge/SDK-@SDK_VERSION@-8b6f47?style=flat-square)
![Platform](https://img.shields.io/badge/Platform-Ubuntu%2022.04-e95420?style=flat-square&logo=ubuntu&logoColor=white)
![GPU](https://img.shields.io/badge/Runtime-NVIDIA%20GPU-76b900?style=flat-square&logo=nvidia&logoColor=white)

安装完成后，用户直接从应用菜单启动 **DM Tactile Studio**。客户机不需要源码仓库、Node.js、npm、Rust、手工激活 Conda 或设置 `PYTHONPATH`。

## 功能

- 双千觉触觉图像、合力、力曲线与链路状态监视；
- 达妙夹爪连接、使能、位置控制与紧急停止；
- 齿轮齿条和丝杠夹爪机械标定；
- 左右触觉安装关系、基线与法向响应标定；
- 未知宽度连续恒力抓取、动态目标力与滑移抑制；
- 导纳参数预设、覆盖与实时控制诊断；
- 系统环境、CAN 适配器、GPU、触觉链路和配置完整性检查。

## 支持环境

| 项目 | 要求 |
| --- | --- |
| 操作系统 | Ubuntu 22.04 LTS x86_64 |
| Python 运行时 | Conda 内 CPython 3.10.12 |
| 电机 | DM-J4310-2EC |
| 适配器 | DM-USB2CAN（经典 CAN 1 Mbps）或 DM-USB2FDCAN（CAN-FD 1 Mbps / 5 Mbps） |
| 触觉传感器 | 双千觉光子触觉，XenseSDK 2.1.2 |
| NVIDIA 驱动 | 580.159.03 或更新版本 |
| GPU | 至少 8 GiB 显存；已验证 RTX 4090 24 GB |
| GPU 运行时 | CUDA Toolkit 12.9.0、cuDNN 9.14.0.64、ONNX Runtime GPU 1.20.0 |

Windows、ARM64、Python 3.11/3.12 和 CPU 触觉推理不属于当前正式交付范围。

## 交付内容

```text
dm-tactile-studio-@STUDIO_VERSION@/
├── README.md
├── SHA256SUMS
├── build-manifest.json
├── install.sh
├── uninstall.sh
├── packages/
│   ├── dm-tactile-studio_@STUDIO_VERSION@_amd64.deb
│   └── dm_gripper_sdk-@SDK_VERSION@-cp310-cp310-linux_x86_64.whl
├── requirements/
│   ├── tactile-runtime.lock
│   └── tactile-system.lock
├── runtime/
├── configs/
│   └── tactile_control.template.json
├── licenses/
└── docs/
    └── index.html
```

桌面 `.deb` 内包含编译后的 Tauri 前端、系统启动器和私有 Python sidecar。Python、SDK、XenseSDK 与 GPU 依赖安装在独立的 `dm_xense` 环境中。

## 安装

### 1. 客户机准备

安装 NVIDIA 驱动 580.159.03 或更新版本，并确认驱动能够识别 GPU：

```bash
nvidia-smi
```

安装基础系统依赖：

```bash
sudo apt update
sudo apt install -y libusb-1.0-0 curl
```

客户机尚未安装 Conda 时，安装 Miniconda：

```bash
curl -fLO https://repo.anaconda.com/miniconda/Miniconda3-latest-Linux-x86_64.sh
bash Miniconda3-latest-Linux-x86_64.sh
source "$HOME/miniconda3/etc/profile.d/conda.sh"
conda init bash
```

重新打开终端后继续安装。

### 2. 校验交付文件

在交付目录根部执行：

```bash
sha256sum -c SHA256SUMS
```

所有文件必须显示 `OK`。校验失败时停止安装并重新获取交付包。

### 3. 一键安装

```bash
./install.sh
```

不要使用 `sudo ./install.sh`。安装器会在需要安装桌面 `.deb` 时单独请求管理员权限，其余 Python 和 GPU 运行时以当前用户身份安装。

安装器自动完成：

1. 检查 Ubuntu、x86_64、NVIDIA 驱动、显存和 libusb；
2. 创建或更新 `dm_xense`；
3. 安装固定版本的 Python、CUDA、cuDNN 与全部哈希锁定依赖；
4. 安装 DM Gripper SDK @SDK_VERSION@；
5. 安装 DM Tactile Studio @STUDIO_VERSION@ 桌面应用；
6. 验证 CUDA provider、动态库、SDK API 和 Python sidecar。

### 4. 启动

从 Ubuntu 应用菜单搜索 **DM Tactile Studio**，也可以从终端启动：

```bash
dm-tactile-studio
```

启动器会自动进入正确的 Conda 环境并设置 GPU 动态库路径，不需要执行 `conda activate`。

## 首次使用

1. 保持夹爪工作区清空，连接 DM-USB2CAN 或 DM-USB2FDCAN 后再给电机上电；USB2CAN 用户需属于 `dialout` 组；
2. 连接左右千觉触觉传感器；
3. 打开 Studio，在夹爪控制页连接并使能电机；
4. 在机械标定页选择齿轮齿条或丝杠机构并完成端点标定；
5. 在双触觉标定页完成左右序列号绑定、无接触基线和法向响应验证；
6. 回到触觉监视页检查画面、力曲线与左右通道；
7. 在触觉力控页从低目标力开始验证连续恒力抓取。

## 数据目录

Studio 的设备数据不写入应用安装目录：

| 数据 | 默认位置 |
| --- | --- |
| 机械标定历史 | `~/.config/dm-gripper/calibrations/mechanical/` |
| 双触觉标定历史 | `~/.config/dm-gripper/calibrations/tactile/` |
| Studio 截图与应用数据 | `~/.local/share/dm-tactile-studio/` |

每次标定生成唯一记录，并由活动索引选择当前配置。重新安装或升级 Studio 不会覆盖标定。

## 部署验收

检查应用、SDK 和 GPU 环境：

```bash
dpkg-query -W dm-tactile-studio
nvidia-smi
source "$(conda info --base)/etc/profile.d/conda.sh"
conda run --name dm_xense dm-gripper-check-environment
```

随后完成以下硬件验收：

- 应用菜单能够启动 Studio；
- 电机连接、使能、停止和状态反馈正常；
- 0%/100% 方向与机械标定一致；
- 两个触觉序列号、画面和力曲线对应正确；
- 紧急停止能够立即结束活动力控；
- 关闭窗口后电机、USB 和相机资源被释放。

## 环境名称

默认环境名为 `dm_xense`。需要自定义时，安装和每次启动必须使用同一值：

```bash
export DM_GRIPPER_ENV=dm_xense_production
./install.sh
DM_GRIPPER_ENV=dm_xense_production dm-tactile-studio
```

如需从应用菜单使用自定义名称，应将 `DM_GRIPPER_ENV` 配置到桌面会话环境；正式部署建议保留默认名称。

## 更新

新版本使用新的完整交付目录执行：

```bash
sha256sum -c SHA256SUMS
./install.sh
```

安装器会更新共享 Conda 环境、SDK wheel 和桌面 `.deb`。设备标定与 Studio 数据目录保持不变。

## 卸载

仅卸载桌面应用：

```bash
./uninstall.sh
```

卸载脚本不会自动删除共享的 `dm_xense` 环境或设备标定，防止影响仍在使用 SDK 的客户程序。

确认没有其他程序使用后，可手工删除运行环境：

```bash
source "$(conda info --base)/etc/profile.d/conda.sh"
conda env remove --name dm_xense
```

设备标定属于生产数据，不应随普通卸载自动删除。

## API 文档

Studio 用户通常不需要编写代码。SDK 的 API 签名、参数、返回值、异常和完整调用示例统一位于离线文档：

```bash
xdg-open docs/index.html
```

README 不重复维护 Python API 示例。

## 故障排查

### 应用菜单中找不到 Studio

```bash
dpkg-query -W dm-tactile-studio
update-desktop-database "$HOME/.local/share/applications"
dm-tactile-studio
```

### 提示找不到 Conda 或 `dm_xense`

回到本交付目录重新执行：

```bash
./install.sh
```

不要用裸 `python3` 启动 Studio sidecar。

### GPU provider 不可用

```bash
nvidia-smi
source "$(conda info --base)/etc/profile.d/conda.sh"
conda run --name dm_xense dm-gripper-check-environment
```

驱动版本、显存、CUDA/cuDNN 动态库或 ONNX Runtime provider 任一不满足时，正式触觉功能不允许降级到 CPU。

### USB 或相机被占用

关闭 DMTool、其他夹爪程序、Xense 相机查看器和重复启动的 Studio。不要同时让两个进程独占同一适配器或触觉设备。

## License

DM Gripper SDK 项目代码采用 MIT License。达妙与千觉供应商组件分别受其原始许可约束，交付包不会重新授权或修改这些组件。
