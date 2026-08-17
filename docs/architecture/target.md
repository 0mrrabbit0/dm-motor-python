# DM Gripper 目标代码库架构

> 状态：Accepted / structural baseline implemented
> 日期：2026-08-17
> 范围：电机驱动、夹爪 SDK、视触觉控制、标定工具、Tactile Studio、文档与交付链路
> 本文定义目标状态，不代表要求一次性重写现有实现。

## 1. 结论

本项目应采用**模块化单仓库（modular monorepo）+ 单一 SDK 产品版本 + 多交付配置**，不拆成微服务，也不继续把所有能力堆在几个大文件中。

核心决策如下：

1. `dm_gripper` 是唯一 Python 包和唯一面向客户的稳定 API 命名空间，不保留其他顶层导入路径。
2. SDK 内部按 `core`、`application`、HAL、基础设施和运行时装配分层；上层只依赖 HAL 接口，厂商驱动不得反向侵入控制算法。
3. 基础版、触觉 GPU 版不是两套源码、两套版本，而是同一 SDK 版本的两种交付配置。构建、安装、文档和版本号只保留一个事实来源。
4. `gripper_calibration.json`、触觉标定和控制参数属于**设备/部署数据**，必须位于包外，并绑定具体设备身份；换电机只更换或重新生成配置，不重新封装 SDK。
5. Studio 是独立应用，依赖 SDK 的公共接口；前端、Tauri 壳和 Python 后端不进入 SDK 核心包。
6. 标定和诊断是产品级 CLI；新硬件能力确认与小型 commissioning 统一属于 Studio，不在 SDK 内维护第二套流程。
7. 构建产物、实验数据、运行日志和生成的 HTML 不进入 Git。发布包只由 CI 从受保护的提交或标签生成。

该选择保留了硬件控制所需的低延迟本地调用，也能让基础位置控制、触觉控制、Studio 和工程工具共享同一套经过验证的实现。

## 2. 调研依据

本方案没有照搬某一家公司的目录，而是提取了适用于本项目的共同约束。

| 官方规范 | 可复用原则 | 在本项目中的落地 |
| --- | --- | --- |
| [Google Engineering Practices：Small CLs](https://google.github.io/eng-practices/review/developer/small-cls.html) | 一个变更只完成一个自洽目标；重构与功能修改分离；生产代码和相应测试一起提交 | 架构迁移拆成可验证的小步，每一步保持 SDK 可运行，不进行“大爆炸重写” |
| [Google Engineering Practices：CL descriptions](https://google.github.io/eng-practices/review/developer/cl-descriptions.html) | 首行用简短祈使句说明做了什么，正文说明为什么和约束 | 提交信息采用 Google 风格：`动词 + 明确对象`，空行后写原因、验证和风险；不强制 Conventional Commits 前缀 |
| [Google Python Style Guide](https://google.github.io/styleguide/pyguide.html) | 使用完整包路径；公共 API 类型标注；通过静态检查尽早发现错误 | 禁止依赖工作目录的相对导入；新增/修改的公共 API 必须有完整类型；CI 执行类型检查 |
| [Azure SDK General Implementation Guidelines](https://azure.github.io/azure-sdk/general_implementation.html) | 客户 SDK 应尽量减少外部依赖，并评估大小、许可证、兼容性和安全风险 | 基础版不加载 Xense/CUDA；触觉依赖延迟导入；供应商二进制必须记录版本、许可证与校验和 |
| [Azure SDK Python Guidelines](https://azure.github.io/azure-sdk/python_design.html) | 稳定 API 使用语义化版本；公共样例应独立可运行；常用场景均有简明样例 | 一个 SDK 版本；破坏性修改升主版本；样例不依赖其他样例的全局变量或隐式环境 |
| [PyPA：src layout](https://packaging.python.org/en/latest/discussions/src-layout-vs-flat-layout/) | 可导入代码位于 `src/`，避免从仓库根目录误导入未安装源码 | 保留 `src/` 布局；打包冒烟测试必须从仓库外目录导入已安装产物 |
| [PyPA：pyproject.toml](https://packaging.python.org/en/latest/guides/writing-pyproject-toml/) | 项目元数据、脚本入口和可选依赖集中声明；可选能力使用 extras | 根 `pyproject.toml` 成为 Python 构建唯一入口；`tactile`、`dev`、`docs` 依赖分组 |
| [Tauri Project Structure](https://v2.tauri.app/start/project-structure/) 与 [Capabilities](https://v2.tauri.app/security/capabilities/) | 前端和 Rust 工程边界明确；按窗口/能力授予最小权限 | Studio 独立到 `apps/tactile_studio`；Rust 只开放白名单命令，前端不能直接访问任意文件或启动任意进程 |
| [Debian Policy：Configuration files](https://www.debian.org/doc/debian-policy/ch-files.html#configuration-files) | 本机配置与软件包分离，升级必须保留本地修改 | 标定文件不进入 wheel/`.so`/deb；系统配置在 `/etc/dm-gripper`，用户配置遵循 XDG 目录 |
| [GitHub Protected Branches](https://docs.github.com/en/repositories/configuring-branches-and-merges-in-your-repository/managing-protected-branches/about-protected-branches) | 生产分支通过评审和必需状态检查保护 | 在云效 Codeup 配置等价规则：保护 `main`、禁止强推、至少一名评审、流水线通过后合并 |
| [SLSA Build Track](https://slsa.dev/spec/v1.2/build-track-basics) | 发布物应能追溯到源码、构建过程和输入 | 发布附带 commit SHA、依赖锁、SHA-256、SBOM 和构建清单；后续再引入签名 provenance |

## 3. 当前代码库审计

审计基于 2026-08-17 的当前工作区。工作区包含尚未提交的功能修改，因此以下结论描述的是“当前实际开发状态”，不等同于某个历史发布标签。

### 3.1 已经做对的部分

- Python 已采用 `src/` 布局。
- 电机、公共夹爪 API 和触觉能力已统一进入 `dm_gripper` 的分层边界。
- 单元测试已覆盖电机、夹爪、触觉服务和示例的若干关键路径。
- 触觉依赖已放入可选依赖组，具备基础版与触觉版分离的雏形。
- Studio 已在独立目录使用 React + Tauri，而不是把 UI 代码混入 Python 包。
- 标定文件外置工作已经开始，方向正确。

### 3.2 主要结构问题

#### A. 一个仓库同时混放源码、产品、工具和产物

根目录同时存在：

- 可发布源码：`src/`
- 桌面产品：`apps/tactile_studio/`
- 产品构建入口：`scripts/build_sdk_wheel.sh`
- 单一打包实现：`packaging/setup.py`、`packaging/build_deb.py` 和 profile 组装器
- 生成物：`build/`、`dist/`、`delivery/`、`sdk_docs/`
- 运行数据：`diag_data/`、Studio commissioning 数据、`tweezer_debug_runs/`

其中当前本地目录约包含 `apps/tactile_studio/src-tauri/target`、`apps/tactile_studio/node_modules`、`diag_data`、`build` 和 `delivery` 等生成或运行数据。即使部分已被忽略，它们仍使源码工作区与运行工作区边界模糊；发布目录也不应作为源码长期跟踪。

#### B. 核心职责集中在超大模块

| 文件 | 当前行数 | 混合的职责 |
| --- | ---: | --- |
| `src/dm_gripper/hal/motor/damiao/controller.py` | 1222 | 模式、轨迹、标定、实时循环、位置/转矩/触觉命令、安全 |
| `src/dm_gripper/application/grasp_service.py` | 1149 | 传感器生命周期、采样同步、控制会话、故障处理、结果生成 |
| `apps/tactile_studio/backend/dm_gripper_studio/server.py` | 1012 | 图像处理、协议 DTO、触觉线程、电机线程、服务端生命周期 |
| `src/dm_gripper/api/client.py` | 527 | 公共 API、设备生命周期、触觉装配和资源管理 |

问题不在“行数本身”，而在一个修改经常同时跨越设备通信、控制律、策略、安全和用户接口，难以独立验证和回退。

#### C. 公共 API 与内部实现边界不清

- 客户入口、实现和示例已经统一使用 `dm_gripper` 的正式分层路径。
- `Gripper` 同时承担 facade、依赖装配和资源管理，触觉能力的可选性容易变成导入期依赖问题。
- 工程脚本需要底层能力时直接触达控制器内部方法，导致脚本和 SDK 实现同步演化。
- 库代码、CLI 输出、线程/信号处理的责任有交叉，曾导致 `Ctrl+C`、设备释放和异常传播互相影响。

#### D. 构建与版本已收敛，但发布门仍需自动化

- 根 `pyproject.toml` 与 `dm_gripper._version` 已成为包元数据和版本的事实来源。
- 基础版和触觉 GPU 版由同一构建产物按 profile 组装，不再维护重复 setup。
- 设备标定不再复制进 wheel、deb 或交付目录；换电机不触发 SDK 重构建。
- 尚需由云效流水线强制执行 clean-build、仓库外安装和制品追溯。

#### E. 工程治理已有本地约束，尚需接入云效门禁

仓库已在 `pyproject.toml` 中统一 pytest、Ruff 和 mypy 配置，并用架构契约测试约束依赖方向。下一步是将无硬件测试、包安装、Studio 构建和硬件在环测试分成明确的云效质量门，并补齐安全策略和代码所有权规则。

## 4. 目标系统边界

目标形态是一个仓库、三个产品面：

```mermaid
flowchart LR
    User[客户程序] --> API[dm_gripper 公共 API]
    CLI[标定/诊断 CLI] --> APP[应用用例层]
    Studio[Tactile Studio / commissioning] --> API
    API --> APP
    APP --> CORE[控制核心与数据模型]
    APP --> INTERFACES[HAL 接口]
    MOTOR[达妙电机驱动] --> INTERFACES
    XENSE[千觉触觉驱动] --> INTERFACES
    MOTOR --> INFRA[配置基础设施]
    RUNTIME[运行时装配] --> APP
    RUNTIME --> MOTOR
    RUNTIME --> XENSE
```

### 4.1 产品面

1. **SDK**：客户代码调用的稳定 API、控制核心、HAL 接口和硬件驱动。
2. **Engineering CLI**：安装、标定、诊断和配置校验；随工程版/完整交付提供，不扩大 SDK 根命名空间。
3. **Tactile Studio**：桌面可视化、诊断、标定、commissioning 和操作应用；只通过公共 API 或明确版本化的本地协议访问 SDK。

### 4.2 不拆微服务的原因

- 电机闭环和触觉采样需要低延迟、确定的本地数据路径。
- 当前部署目标是一台 Ubuntu 工控机和直接连接的 USB/CAN-FD/相机设备。
- 网络服务会增加故障模式、部署成本和时序不确定性，却没有独立扩缩容收益。

Studio 的前后端进程边界可以保留，但它是本地应用边界，不是远程微服务架构。

## 5. 目标目录树

```text
dm-motor-python/
├── README.md
├── CHANGELOG.md
├── LICENSE
├── CONTRIBUTING.md
├── SECURITY.md
├── pyproject.toml                  # Python 构建、版本、依赖和质量工具唯一入口
├── package-lock.json               # 仅当仓库级前端工作区确有必要；否则留在 Studio
│
├── src/
│   ├── dm_gripper/
│   │   ├── __init__.py             # 只导出稳定公共 API
│   │   ├── api/
│   │   │   ├── client.py           # Gripper facade/context manager
│   │   │   ├── config.py           # 类型化公共配置
│   │   │   ├── models.py           # 状态和结果对象
│   │   │   └── errors.py           # 稳定异常层次
│   │   ├── core/
│   │   │   ├── models.py           # 无硬件依赖的核心对象
│   │   │   ├── kinematics.py       # 齿轮齿条/丝杠机构策略与单位换算
│   │   │   ├── safety.py           # 不可绕过的硬安全不变量
│   │   │   └── control/
│   │   │       ├── position.py
│   │   │       ├── force.py
│   │   │       ├── admittance.py
│   │   │       ├── slip.py
│   │   │       └── friction.py
│   │   ├── application/
│   │   │   ├── gripper_service.py  # 位置/开合/生命周期用例
│   │   │   ├── grasp_service.py    # 触觉抓取用例
│   │   │   └── calibration.py
│   │   ├── hal/
│   │   │   ├── interfaces/
│   │   │   │   ├── gripper_actuator.py # GripperActuatorPort
│   │   │   │   └── tactile_sensor.py   # TactileSensorPort
│   │   │   ├── motor/
│   │   │   │   └── damiao/
│   │   │   │       ├── device.py
│   │   │   │       └── controller.py
│   │   │   ├── tactile/
│   │   │   │   └── xense/
│   │   │   │       ├── sensor.py
│   │   │   │       └── validation.py
│   │   │   └── registry.py          # 驱动注册和厂商选择
│   │   ├── infrastructure/
│   │   │   └── config/
│   │   │       ├── calibration.py
│   │   │       ├── friction_model.py
│   │   │       └── json_store.py
│   │   ├── runtime/
│   │   │   ├── composition.py      # 依赖装配入口
│   │   │   ├── control_loop.py
│   │   │   └── lifecycle.py
│   │   └── cli/
│   │       └── check_environment.py # 可重复的运行环境验收
│
├── apps/
│   └── tactile_studio/
│       ├── frontend/                # React/Vite
│       ├── src-tauri/               # Rust 壳、进程与权限边界
│       ├── backend/                 # Studio 协调、DTO 与模拟预览
│       └── protocol/                # 版本化 JSON Schema/消息定义
│
├── configs/
│   ├── examples/                    # 可复制模板，不含真实设备标定
│   └── schemas/                     # calibration/control JSON Schema
│
├── examples/
│   ├── position/
│   ├── force/
│   ├── tactile/
│   └── studio/
│
├── tests/
│   ├── unit/
│   │   ├── core/
│   │   └── application/
│   ├── contract/                    # 公共符号、签名、异常和配置 schema
│   ├── integration/                 # 模拟 USB/Xense/线程生命周期
│   ├── hardware/                    # 专用 runner 上的 HIL 测试
│   ├── packaging/                   # clean install/import/examples smoke test
│   └── fixtures/
│
├── docs/
│   ├── architecture/
│   │   ├── target.md
│   │   └── adr/
│   ├── api/                         # 保持既有视觉系统的离线 API 页面源文件
│   ├── guides/
│   ├── operations/
│   ├── research/
│   └── release-notes/
│
├── packaging/
│   ├── profiles/
│   │   ├── basic.toml
│   │   └── tactile-gpu.toml
│   ├── wheel/
│   ├── debian/
│   ├── delivery/
│   └── docs/
│
├── third_party/
│   └── dm_device_sdk/
│       ├── LICENSES/
│       ├── NOTICE
│       └── ...
│
└── .ci/                             # 平台无关的检查/构建入口，云效流水线调用
```

### 5.1 哪些目录不再作为源码目录

| 当前目录 | 目标处理 |
| --- | --- |
| `sdk_build/` | 合并到 `packaging/`；删除重复的 setup、README 复制和版本定义 |
| `sdk_docs/` | 页面源文件进入 `docs/api/`；生成站点成为 CI artifact |
| `delivery/` | 不再跟踪；发布包上传到云效制品库/Release |
| `build/`、`dist/` | 统一输出到被忽略的 `out/` 或 CI 临时目录 |
| `diag_data/`、`tweezer_debug_runs/` | 移至运行状态目录或显式 `--output-dir`；仅小型脱敏 fixture 可进入 `tests/fixtures/` |
| `scripts/` | 产品脚本变成 `dm-gripper-*` CLI；已被 Studio 覆盖的一次性工具直接删除 |
| `apps/tactile_studio/dist/`、`apps/tactile_studio/src-tauri/target/` | 只作为构建缓存/制品，不进入 Git |
| `vendor/` | 更名 `third_party/`，补齐来源、许可证、版本与校验和 |

## 6. 模块依赖规则

下表中的“可依赖”是允许的直接导入方向；未列出的方向默认禁止。

| 模块 | 可依赖 | 禁止依赖 |
| --- | --- | --- |
| `core` | Python 标准库、NumPy（仅确有必要的数值类型） | HAL、USB、Xense、文件系统、Studio、CLI |
| `hal/interfaces` | `core`、`typing`/`collections.abc` | 具体设备 SDK、文件系统 |
| `application` | `core`、`hal/interfaces` | 厂商驱动、`usb_class`、`xensesdk`、Tauri |
| `hal/motor`、`hal/tactile` | `core`、`hal/interfaces`、`infrastructure`、经批准的供应商依赖 | `api`、Studio、CLI |
| `hal/registry.py` | HAL 接口和厂商驱动 | `api`、Studio |
| `infrastructure` | `core`、标准库 | 厂商硬件 SDK、`api`、Studio |
| `runtime` | `application`、HAL、`infrastructure` | Studio 前端 |
| `api` | `core`、`application`、`runtime` | 厂商驱动、CLI、Studio |
| `cli` | 公共/工程用例接口 | 控制器私有字段、Studio |
| `apps/tactile_studio` | SDK 公共 API、版本化协议 | HAL 具体驱动和 SDK 私有实现 |
| `examples` | `from dm_gripper import ...` 等稳定 API | 私有模块和未声明的顶层包 |

CI 应使用 import contract 测试或 AST 检查执行这些规则，而不是只写在文档中。

### 6.1 实时控制路径

实时循环必须满足以下额外约束：

- 使用 `time.monotonic()`/单调时钟，不依赖墙上时间。
- 循环内不读写 JSON、不访问网络、不生成图像、不做无界队列操作。
- 传感器采集和电机控制通过有界快照/缓冲区交互；过期数据有明确时间戳。
- 控制律尽量实现为纯函数或显式状态对象，输入为采样与配置，输出为命令与诊断量。
- **硬安全**（转矩、速度、行程、通信超时、传感器失效）与**应用策略**（目标力、滑移增益、接触搜索速度）分层。策略可以调参，硬安全只能通过受审配置变更。
- 库不安装进程级信号处理器；CLI/Studio 捕获 `SIGINT`，通过取消令牌请求控制会话停止，然后由统一生命周期组件释放相机与 USB。

## 7. 公共 API 目标

### 7.1 稳定面

`dm_gripper/__init__.py` 只导出客户需要且承诺兼容的对象，例如：

```python
from dm_gripper import (
    AdmittanceConfig,
    AdmittanceProfile,
    ForceGraspResult,
    Gripper,
    HardwareConfig,
    MechanismType,
    SlipControlConfig,
    TactileControlError,
    TactileControlState,
)
```

规则：

- 公共函数和方法必须有参数类型、返回类型、单位、范围、默认值、超时和异常说明。
- 物理量名称携带单位，例如 `target_force_n`、`speed_mm_s`、`timeout_s`。
- 新增复杂返回值使用 dataclass/枚举/稳定异常；现有 `get_state()` 的字典键集作为稳定契约固定，不返回结构不定的临时字段。
- `Gripper` 保留 context manager 和显式 `close()`；`close()` 必须幂等。
- 触觉依赖在调用 `connect_tactile()` 或触觉 API 时才加载。基础位置控制的导入和启动不能要求 Xense、CUDA 或 ONNX Runtime。
- SDK 内部使用标准 `logging`，不得直接 `print()`；终端文案由 CLI/示例负责。
- 新增高级参数先进入类型化配置对象，避免不断扩大单个方法的参数列表。

### 7.2 API 演进策略

- 在首个稳定版 `1.0.0` 之前完成命名空间收敛。
- `from dm_gripper import Gripper` 是唯一客户入口；1.0 前不保留已确认废弃的实验接口。
- 不新增第二个顶层 SDK 包；内部模块变动不能改变 `dm_gripper` 公共接口。
- 公共 API 删除、重命名、默认行为改变均视为破坏性修改。
- CI 保存并比较公共符号/签名快照，变更必须显式审批并记录到 changelog。

## 8. 设备配置与标定架构

这是当前封包逻辑最需要固定的边界。

### 8.1 三类数据

| 类型 | 示例 | 是否进入 SDK 包 | 生命周期 |
| --- | --- | --- | --- |
| 程序默认值 | 控制器通用默认参数、JSON Schema | 是 | 随 SDK 版本更新 |
| 设备配置 | CAN ID、波特率、传感器序列号、机构类型 | 否 | 随设备部署更新 |
| 设备标定/commissioning | 开闭角、真实行程、摩擦模型、能力边界、触觉校准 | 否 | 每台夹爪独立生成，可跨 SDK 升级保留 |

### 8.2 推荐布局

系统级部署：

```text
/etc/dm-gripper/
├── active-device.json
└── devices/
    └── <gripper-id>/
        ├── device.json
        ├── gripper_calibration.json
        ├── tactile_calibration.json
        └── tactile_control.json
```

非 root 用户部署使用：

```text
${XDG_CONFIG_HOME:-~/.config}/dm-gripper/devices/<gripper-id>/...
```

运行数据使用：

```text
${XDG_STATE_HOME:-~/.local/state}/dm-gripper/runs/<timestamp>/...
```

查找优先级固定为：

1. API/CLI 显式传入的配置路径；
2. `DM_GRIPPER_CONFIG_DIR`；
3. XDG 用户配置；
4. `/etc/dm-gripper` 系统配置。

找不到真实标定时，SDK 必须报出可操作的错误，不能静默使用另一台电机的内置标定。

### 8.3 配置文件最小元数据

每个设备文件至少包含：

```json
{
  "schema_version": 1,
  "device_id": "gripper-001",
  "motor": {
    "serial_number": "...",
    "can_id": 1
  },
  "created_at": "2026-08-17T00:00:00Z",
  "created_by_sdk": "0.3.0",
  "data": {}
}
```

连接时校验配置中的设备身份。允许人工确认后的显式迁移，不允许因文件名相同而自动套用。

## 9. 构建与交付架构

### 9.1 一个版本，多个交付配置

Git 标签是发布版本事实来源，Python 包通过构建元数据读取该版本。以下制品共享同一 SDK 版本：

```text
dm-gripper-sdk-0.3.0-wheel-linux-x86_64.whl
dm-gripper-sdk-0.3.0-basic-linux-x86_64.tar.gz
dm-gripper-sdk-0.3.0-tactile-gpu-linux-x86_64.tar.gz
dm-gripper-studio-0.3.0-linux-x86_64.deb
```

基础版和触觉版的差异只来自 `packaging/profiles/*.toml`：依赖、示例、文档和系统检查不同，不允许复制并修改第二份 Python 源码。

### 9.2 依赖配置

- 默认依赖：夹爪基础控制运行所需的最小集合。
- `tactile` extra：XenseSDK、ONNX Runtime、OpenCV 等触觉能力。
- `dev` dependency group：pytest、类型检查、lint、构建工具。
- API HTML 采用仓库内既有静态视觉系统，不引入运行时文档依赖。
- 客户 GPU 环境使用经验证的锁文件/安装器；不能用开发者当前 Conda 环境作为隐式构建输入。

### 9.3 发布流水线

发布只在受保护标签触发：

1. 检出干净提交并记录 commit SHA。
2. 执行格式、lint、类型、单元、契约和集成测试。
3. 在干净 Ubuntu 环境构建 wheel/`.so`，不得从工作区复制历史 `build/`。
4. 分别安装 basic 与 tactile-gpu 配置并在仓库外执行 import/示例冒烟测试。
5. 构建 Studio 并验证 Tauri capability 白名单。
6. 校验并复制 API HTML，生成 changelog、依赖清单、SBOM、SHA-256 和 `build-manifest.json`。
7. 将制品上传云效制品库；Git 仓库不保存生成的 delivery 目录。

`build-manifest.json` 至少记录：版本、commit、构建时间、构建镜像、Python/Ubuntu/架构、profile、锁文件哈希和全部制品哈希。

## 10. 测试与质量门

### 10.1 测试分层

| 层级 | 默认是否进 MR | 目标 |
| --- | --- | --- |
| Unit | 是 | 纯控制律、运动学、配置校验、错误路径；无硬件 |
| Contract | 是 | 公共 API 符号/签名、单位、异常、JSON Schema 兼容 |
| Integration | 是 | 模拟电机/触觉源、线程停止、超时、资源释放 |
| Packaging | 是 | clean install、基础版不依赖 Xense、触觉版依赖完整、仓库外导入 |
| Studio frontend/Rust | 是 | TypeScript、组件、Rust、IPC schema 和构建 |
| Hardware-in-the-loop | 专用 runner/发布前 | CAN-FD、真实电机、双触觉、急停和重复开合 |
| Long-run | 夜间 | 通信恢复、内存/线程泄漏、数小时保持和重复重连 |

### 10.2 合并门槛

建议云效 `main` 分支必需检查：

- Python format/lint；
- Python type check；
- unit + contract + integration；
- package build + clean-install smoke；
- frontend lint/test/build；
- Rust `fmt`/`clippy`/test；
- 依赖许可证和已知漏洞扫描。

硬件用例不能伪装成普通单元测试；使用 `hardware` marker 和专用 runner。没有硬件的 MR 流水线必须稳定可重复。

## 11. 文档与治理

### 11.1 文档分工

- 根 `README.md`：产品定位、支持矩阵、安装、五分钟快速开始、API 与故障排查入口。
- `docs/api/`：维护当前离线 API 查询网站；签名、参数、错误码和示例必须由契约测试与源码审查保持一致。
- `docs/guides/`：位置控制、力控、触觉、Studio 等任务导向教程。
- `docs/operations/`：部署、USB 权限、CUDA/Xense、标定备份、升级与恢复。
- `docs/architecture/adr/`：影响模块边界、公共 API、配置格式和安全策略的决策记录。
- `docs/research/`：论文与技术调研；不混入客户安装路径。
- 旧的学习笔记不出现在正式交付导航中；有保留价值的内容改写为 research/ADR，否则归档或删除。

### 11.2 变更规范

- 一个提交完成一个自洽目标，并携带对应测试。
- 行为保持不变的重构与行为修改分开提交。
- 提交首行使用简短祈使句，例如 `Separate device calibration from SDK artifacts.`；空行后说明 why、验证和已知风险。
- 合并请求必须说明：问题、设计、公共 API/配置影响、测试证据、硬件验证、回退方式。
- 修改 `core/control`、`safety`、`packaging`、Tauri capability 或公共 API 时要求对应 owner 审核。
- 第三方二进制更新必须同时更新来源、版本、许可证、校验和和兼容测试。

## 12. 从当前仓库迁移的阶段

迁移必须保持每个阶段都能运行、能测试、能回退。

### Phase 0：建立基线，不改控制效果

- 固定当前通过的测试、硬件命令和公共 API 快照。
- 增加架构文档、贡献规范、许可证/安全说明和云效最小流水线。
- 明确所有生成目录并停止跟踪新的构建/运行产物。
- 统一标定配置的包外查找规则和 schema；验证换电机不重打 SDK。

退出条件：干净 clone 可以执行无硬件测试和打包；修改标定不会修改 `site-packages` 或 SDK 制品。

### Phase 1：收敛构建与版本

- `pyproject.toml` 成为唯一包元数据。
- 合并基础版/触觉版构建器，共用一个版本和一份 SDK 源码。
- 将 profile 差异声明化，删除复制源码/README/配置的重复逻辑。
- 添加仓库外 clean-install smoke test。

退出条件：同一提交一次构建得到 basic/tactile 两种交付，二者版本与哈希清单可追溯。

### Phase 2：先拆最危险的职责，不改算法

- 从电机控制器提取运动学、轨迹、安全监督和命令发送。
- 从 `grasp_service.py` 提取传感器会话、抓取会话和结果/诊断生成。
- 将新硬件能力确认和小型 commissioning 工作流放入 Studio，以公共 HAL/API 组合实现。
- 将 `studio_server.py` 移到 `apps/tactile_studio/backend`，图像/协议/电机线程分别测试。

退出条件：现有示例和硬件行为不变；核心依赖方向测试通过。

### Phase 3：公共 API 与应用边界

- `dm_gripper` 根命名空间只保留稳定 facade、模型和异常。
- 示例只使用公共 API。
- `src` 下只保留 `dm_gripper`，所有示例和工具完成统一导入。
- Studio 只消费公共 API/版本化 IPC，不读取 SDK 私有字段。

退出条件：公共 API 文档与源码契约一致，API 快照和所有客户示例通过。

### Phase 4：正式发布治理

- 云效保护 `main` 和标签，执行全量质量门。
- 发布生成 SBOM、校验和、构建清单和签名/attestation。
- 专用硬件 runner 执行发布前 HIL；长稳测试进入夜间任务。
- 清除 Git 历史中的当前交付并非本阶段必需；先停止继续提交二进制产物，再单独评估历史清理风险。

退出条件：任意客户制品可以定位到唯一提交、构建配置和依赖集合。

## 13. 验收标准

当以下条件同时满足时，可认为目标架构落地：

1. 客户只需理解 `dm_gripper`，基础和触觉能力有统一版本与错误模型。
2. 换电机或重新标定只更新设备目录，任何 SDK wheel/`.so`/deb 的哈希不变。
3. 基础版在没有 Xense/CUDA 的环境可导入并完成位置控制；触觉版在规定 GPU 基线上通过环境检查与双传感器采集。
4. 控制算法可通过 HAL 模拟实现单测，厂商驱动可独立做集成/HIL 测试。
5. 标定和诊断 CLI 不再包含主要算法，也不调用未声明的私有属性；commissioning 只在 Studio 提供。
6. Studio 后端不位于 SDK 触觉核心模块中，Tauri 只开放最小命令与文件/进程权限。
7. 仓库不跟踪 build、dist、delivery、运行日志、相机原始数据和生成站点。
8. `main` 只能通过评审和必需流水线合并，提交记录说明 what/why，功能与重构可独立回退。
9. 每个发布物具有版本、commit、依赖锁、SHA-256、SBOM 和构建清单。

## 14. 建议立即执行的第一批变更

第一批只做架构“护栏”，不碰已经调好的控制参数和控制律：

1. 将本文作为 ADR/RFC 审核并冻结目录、依赖和配置归属。
2. 建立当前行为基线：公共 API 快照、现有 163 项无硬件测试、关键硬件命令及已知结果。
3. 增加云效最小流水线，先执行现有 pytest 和 clean-install smoke。
4. 完成设备配置解析器：显式路径/XDG/`/etc` 优先级、设备身份校验、schema 版本。
5. 合并重复打包入口，先实现“一份源码、一个版本、两个 profile”，暂不移动核心模块。
6. 停止跟踪新的 delivery/诊断/运行产物，并把输出目录统一到包外。

完成这六项后，再进入大文件拆分。这样可以先消除“标定变化导致重打 SDK”“交付目录拿到旧代码”“重构时无法证明行为没变”这三类最高频风险。
