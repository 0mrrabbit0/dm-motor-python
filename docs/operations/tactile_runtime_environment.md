# 视触觉运行环境基线

本文件定义千觉光子触觉服务的首个受支持软件环境。升级任一锁定项前，必须重新执行传感器采集、推理、掉帧和夹爪控制回归测试。

## 版本基线

| 层级 | 固定版本/约束 | 说明 |
| --- | --- | --- |
| 操作系统 | Ubuntu 22.04 LTS x86_64 | 当前验证主机为 Ubuntu 22.04.5 |
| glibc | **2.35-0ubuntu3.13**；最低 2.31 | Xense wheel 标签为 `manylinux_2_31_x86_64` |
| CPython | **3.10.12** | 与 Xense wheel 及现有 DM `usb_class.cpython-310` ABI 一致 |
| DM Gripper SDK | 0.2.1 | 连续触觉力位融合接口版本 |
| XenseSDK | **2.1.2** | 固定 CPython 3.10/Linux x86-64 wheel 和 SHA-256 |
| NumPy | **2.2.4** | XenseSDK 2.1.2 要求 `numpy<=2.2.4` |
| OpenCV Python | **4.12.0.88** | XenseSDK 2.1.2 允许的最高版本 |
| ONNX Runtime GPU | **1.20.0** | XenseSDK `onnx` extra 要求 `<=1.20` |
| CUDA Toolkit | **12.9.0** | 千觉官方新版本安装示例；属于 ORT 1.20 支持的 CUDA 12 系列 |
| cuDNN | **9.14.0.64**，CUDA 12 build | NVIDIA 官方仓库中明确约束 `cuda-version >=12,<13` 的版本 |
| libusb | **2:1.0.25-1ubuntu2** | DM-FDCAN 运行时依赖 |
| build-essential | **12.9ubuntu3** | 构建 `cypack==0.1.2` |
| GCC/G++ | **11.4.0-1ubuntu1~22.04.3** | `cypack==0.1.2` 本机构建基线 |
| Python 开发头文件 | **3.10.12-1~22.04.16** | `python3.10-dev`，构建 `cypack` 使用 |

Python 的完整传递依赖及哈希记录在 [`requirements/tactile-runtime.lock`](../../requirements/tactile-runtime.lock)，达妙与千觉的统一入口为 [`requirements/dm-xense-runtime.txt`](../../requirements/dm-xense-runtime.txt)，系统基线记录在 [`requirements/tactile-system.lock`](../../requirements/tactile-system.lock)。XenseSDK 和 DM wheel 都使用精确文件及 SHA-256，避免解析到其他 Python ABI、平台或后续版本。

XenseSDK 2.1.2 依赖的 `cypack==0.1.2` 只有源码分发包，因此构建机需要 `build-essential` 和 `python3.10-dev`。正式交付时应在受控构建机上预先构建 wheel，再随交付包安装；不应让最终使用方临时联网编译。

## 为什么选择这组版本

- 千觉官方推荐 Python 3.9 或 3.10；现有 DM 二进制扩展只支持 CPython 3.10，因此统一使用 3.10.12。
- XenseSDK 2.1.2 是冻结时 PyPI 最新版本，并提供 `cp310-manylinux_2_31_x86_64` wheel。
- 首版需要读取深度和力推理结果，因此启用 `xensesdk[onnx]`，并显式固定 `onnxruntime-gpu==1.20.0`。
- ONNX Runtime 官方兼容表规定 1.20.x 的 PyPI CUDA 构建使用 CUDA 12.x 和 cuDNN 9.x；cuDNN 8 与 cuDNN 9 不可混用。

## 安装

开发和 CI 使用锁文件安装，不直接运行 `pip install xensesdk`：

```bash
python3.10 -m pip install --require-hashes \
  -r requirements/tactile-runtime.lock
```

最终交付仍采用系统级安装包/服务安装流程，不要求 SDK 使用方手工创建虚拟环境。锁文件用于构建交付包和复现实验环境，不代表最终用户的操作步骤。

## GPU 运行时要求

XenseSDK 官方文档给出的新版本方案为 `onnxruntime_gpu>1.18.0` 配合 CUDA 12.9 和 cuDNN。此项目选择 ONNX Runtime GPU 1.20.0，并将系统运行时固定为：

```text
CUDA Toolkit 12.9.0 + cuDNN 9.14.0.64 (CUDA 12 build)
```

驱动版本不在 Python 锁文件中。部署时必须验证：

```bash
nvidia-smi
python3.10 scripts/check_tactile_environment.py
```

S0 原始帧采集使用 `disable_infer=True`，CUDA 动态库未就绪时环境检查输出警告但不阻塞 S0。进入深度/力推理和 S1 验收前，CUDA 动态库及真实 GPU session 必须通过；运行时不得静默回退到性能未知的 CPU 路径。

## 升级流程

1. 修改 `requirements/tactile-runtime.in` 中的目标版本。
2. 使用文件头记录的命令重新生成 lock 文件。
3. 在独立环境执行 `--require-hashes` 安装和环境检查。
4. 完成 Xense 数据形状、帧率、延迟、断线恢复和控制回归测试。
5. 更新本文件的兼容矩阵后，才能合入升级。

## 当前主机状态

当前主机满足 Ubuntu、x86-64、glibc、CPython、libusb、达妙 SDK 和 XenseSDK 基线；NVIDIA 驱动可识别 RTX 4090。CUDA 12.9/cuDNN 9 动态库已完成解析，XenseSDK 实机日志确认推理 session 使用 GPU，`Depth`、`Marker2D`、`Force` 和 `ForceResultant` 已完成基础冒烟测试。力轴、单位和传感器偏置仍需在 S1 标定后验收。

## 依据

- [千觉 XenseSDK 安装文档](https://xensesdk-cn.readthedocs.io/zh-cn/latest/XenseSDK/usr/Installation.html)
- [XenseSDK 2.1.2 PyPI 页面](https://pypi.org/project/xensesdk/2.1.2/)
- [ONNX Runtime CUDA Execution Provider 兼容表](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html)
