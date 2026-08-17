# DM Tactile Studio

DM Tactile Studio 是 Xense 双触觉传感器与 DM4310 夹爪的一体化桌面工作台。界面使用
Tauri 2 + React 19 + TypeScript，硬件层继续复用项目现有的 Python SDK。Tauri 监管独立
Python 进程，GUI 不会执行阻塞 USB I/O；两者只通过逐行 JSON 事件协议通信。

## 安装与启动

使用项目的 CPython 3.10 环境安装触觉依赖，并安装前端依赖：

```bash
python -m pip install -e '.[tactile]'
cd apps/tactile_studio
npm install
cd ..
```

默认以只读方式观察另一个触觉程序，不打开 Xense 设备：

```bash
PYTHONPATH=src python apps/tactile_studio/launch.py
```

例如先运行 `10_direct_tactile_force_grasp.py`，再执行上面的命令。SDK 中的
`Gripper.connect_tactile()` 会自动发布最新的双侧传感器状态、图像和推理输出；Studio
通过用户私有的 Unix Socket 订阅，停止或切换画面都不会接管设备，也不会阻塞力控采集。
若 Studio 先启动，它会停留在等待状态，触觉程序启动后自动接入。

让 Studio 独立拥有并自动检测一到两个 Xense 传感器：

```bash
PYTHONPATH=src python apps/tactile_studio/launch.py --direct --inference
```

桌面启动器会探测可同时导入 XenseSDK、DM `usb_class` 和 OpenCV 的 CPython
3.10 解释器。即使外层终端当前激活的是 Python 3.11+ 环境，硬件后端也会切换到兼容
环境；如需固定解释器，可设置 `DM_TACTILE_STUDIO_PYTHON=/path/to/python`。

明确选择左右传感器：

```bash
PYTHONPATH=src python apps/tactile_studio/launch.py \
  --direct --serial LEFT_SERIAL --serial RIGHT_SERIAL --inference
```

无需硬件的完整双通道预览：

```bash
PYTHONPATH=src python apps/tactile_studio/launch.py \
  --mock --mock-sensors 2 --inference
```

首次运行会编译 Tauri 开发程序。建议始终通过上面的 Python 启动器运行。若从 `studio`
目录直接执行 `npm run tauri dev`，应先设置 `DM_TACTILE_STUDIO_PYTHON`，否则 Tauri
只能使用当前 `PATH` 中的 `python3`。

已有标定时，Studio 会从
`${XDG_CONFIG_HOME:-~/.config}/dm-gripper/calibrations/mechanical/active.json`
解析当前记录并锁定齿轮齿条或丝杠机构。每次成功机械标定都会生成新的唯一 JSON，旧记录
不会被覆盖。显式 `--calibration` 或源码根目录旧文件只作为迁移前的初始输入。

### 双触觉标定

在“标定中心 → 双触觉标定”中完成：

1. 使用“主动连接”按左右顺序连接两块 Xense，并启用推理输出。
2. 确认左右安装顺序和双侧无接触，启动无接触校零与基线采集。
3. 按页面提示依次稳定按压左侧、右侧，并分别点击采集。
4. 完全释放双侧，点击“验证并保存”。

每次成功结果都是可直接传给 `connect_tactile(..., config_path=...)` 的完整配置，包含
`left`、`right`、`runtime` 和 `direct_force`。新标定只更新传感器标定结果，控制参数沿用
当前配置，不会在重新校零时恢复默认值。

默认归档目录：

```text
${XDG_CONFIG_HOME:-~/.config}/dm-gripper/calibrations/tactile/
```

目录中的历史 JSON 不会被覆盖，`active.json` 指向当前使用版本。无外部标准力时继续使用
Xense `ForceResultant` 的出厂牛顿尺度，轻压步骤只识别法向轴、方向和安装响应。

完整标定范围和后续 Studio 集成顺序见
[`studio_calibration_plan.md`](../operations/studio_calibration_plan.md)。
首次标定时无需增加启动参数：在“机械标定”页面的“机械传动构型”下拉框选择
“齿轮齿条平行夹爪”或“丝杠平行夹爪”，确认工作区清空后再开始标定。选择结果会和
开闭角、物理行程一起写入标定文件。

丝杠 LuGre 模型只在显式增加 `--friction-model /path/to/model.json` 时加载。

## 四个工作区

- **触觉场**：以中央双侧标本台显示表面、深度、法向力场和矢量覆盖；同时显示六维
  合力、帧率、数据年龄、推理后端和最近 12 秒力曲线。双侧传感器不再拆成八张同权卡片。
- **夹爪控制**：提供百分比、毫米和弧度定位，完全开合，恒扭矩，转矩限幅位置闭合，
  保持/禁用/立即停机，以及实时开度、速度、扭矩、温度曲线和控制参数编辑。
- **标定中心**：机械页完成构型选择、限位搜索、方向确认、闭合端置零和映射保存，并提供
  空载最大打开速度测试；双触觉页完成左右绑定、无接触基线、双侧法向响应和释放回零验证。
- **系统诊断**：集中显示 Python 引擎、Xense 通道、DM4310 控制循环、行程映射、
  推理输出契约、数据延迟和带时间戳的操作/异常事件。

## 记录、截图和快捷键

直接硬件、模拟和回放模式中的样本记录仍使用 `TactileRecorder` 的逐帧安全格式。点击
左下角“样本记录”或触觉场中的“记录样本”，默认写入
`diag_data/tactile_recordings/<时间戳>`；也可以在启动时传入 `--record DIRECTORY`。
共享观察模式不持有原始设备，原始样本应由正在运行的触觉控制程序负责记录。

- `Space`：暂停或继续触觉画面；
- `Ctrl+S`：保存完整应用截图到 `diag_data/tactile_screenshots`；
- `Ctrl+Shift+Space`：从任何工作区请求立即停机。

## 安全边界

应用启动时不会自动打开 CAN-FD 适配器；只有明确点击“连接并使能”后才会创建夹爪
控制器。标定会主动接触两侧机械硬限位，必须先清空夹爪工作区并保留物理断电路径。
关闭应用会先请求停止 Python 引擎，控制器随后停止当前命令、禁用电机并关闭适配器。

## 无界面与协议模式

原有 OpenCV 渲染器保留给 CI 和脚本截图：

```bash
PYTHONPATH=src python apps/tactile_studio/launch.py \
  --mock --headless --frames 10 --snapshot /tmp/tactile.png
```

`--backend` 是 Tauri 使用的内部模式：标准输入接收命令 JSON，标准输出发送状态、图像、
命令结果和标定事件。它不依赖 Qt，也可以在测试中独立启动。

## 前端开发和构建

```bash
cd apps/tactile_studio
npm run dev          # 浏览器开发预览；追加 ?preview=1 使用显式模拟数据
npm run build        # TypeScript + Vite 生产构建
npm run tauri -- dev # 原生窗口 + Python 硬件引擎
cargo check --manifest-path src-tauri/Cargo.toml
```

项目的视觉 token、组件、工作区与 Tauri 原生桥分别位于
`apps/tactile_studio/src/styles.css`、`apps/tactile_studio/src/components`、
`apps/tactile_studio/src/pages` 和 `apps/tactile_studio/src-tauri/src/lib.rs`。
