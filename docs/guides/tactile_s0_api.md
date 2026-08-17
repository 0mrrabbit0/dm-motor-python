# 视触觉 S0 基础接口

S0 只负责千觉光子传感器的原始数据链路，不连接、不初始化也不控制 DM 夹爪电机。默认创建 Xense 设备时使用 `disable_infer=True`，因此不要求 CUDA/cuDNN 可用。

## 能力范围

- 枚举千觉传感器并返回序列号与相机 ID；
- 按序列号打开左右传感器；
- 默认在同一帧读取 `Rectify` 和 `TimeStamp`；
- 统一帧号、传感器时间戳、主机单调时间、输出有效位和推理状态；
- 校验空帧、数组形状、NaN、Inf 和时间戳；
- 统一异常与稳定错误码；
- 支持无硬件 mock、逐帧录制和离线回放。

深度、力和标记等输出已经预留在 `TactileSample` 中，但 S0 默认不请求。未请求的数据返回 `None`，不会伪装为零值。

## 环境隔离

当前工作站会通过 `PYTHONPATH` 注入 ROS 包，并默认加载 `~/.local` 的用户包。运行统一环境时建议使用：

```bash
conda activate dm_xense
export PYTHONNOUSERSITE=1
unset PYTHONPATH
export PYTHONPATH="$PWD/src"
```

这样可确保达妙和千觉都从 `dm_xense` 环境加载。

## 枚举设备

```python
from dm_gripper import XenseSensor

for device in XenseSensor.enumerate():
    print(device.serial_number, device.camera_id)
```

命令行方式：

```bash
PYTHONPATH=src python examples/06_tactile_monitor.py --list
```

## 读取原始数据

```python
from dm_gripper import XenseSensor

with XenseSensor("OG000265", disable_infer=True) as sensor:
    sample = sensor.read()
    print(sample.frame_seq)
    print(sample.sensor_timestamp_s)
    print(sample.rectify.shape)
    print(sample.depth)  # S0 默认未请求，因此为 None
```

设备临时断开后，可由上层服务执行有限次数重连：

```python
sensor.reconnect(attempts=3, delay_s=0.5)
```

`reconnect()` 不会无限重试；重试全部失败时保留明确的设备错误，由后续服务层决定退避和告警策略。

运行只读监控：

```bash
PYTHONPATH=src python examples/06_tactile_monitor.py --serial OG000265 --frames 300
```

该示例默认启动完整 Tauri 工作台。应用启动时只采集触觉数据，不会自动打开 CAN-FD；
只有操作者在夹爪控制页明确选择“连接并使能”后才加载 `dm_motor` 并发送电机命令。

## 实时可视化

可视化工具不连接或控制夹爪电机。S0 独立采集需要显式选择 `--direct`；该模式会打开
并独占当前枚举到的一片或两片传感器：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py --direct
```

也可以明确指定左右两片传感器：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --direct \
  --serial LEFT_SERIAL \
  --serial RIGHT_SERIAL
```

普通启动默认显示校正后的视触觉相机画面、六维合力滚动曲线，以及序列号、帧号、
主机数据年龄、帧率、有效输出和推理状态。窗口快捷键：

- `Space`：暂停或继续；
- `Ctrl+S`：保存完整应用截图；
- `Ctrl+Shift+Space`：立即停止并禁用夹爪。

如果只需要 S0 原始图像、不希望运行任何 GPU 推理：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py --direct --raw
```

显示的同时录制原始样本：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --direct \
  --record diag_data/xense_viewer_001
```

双传感器模式会在指定目录下按序列号建立两个独立录制目录。

使用 Mock 数据检查画面与力曲线，不需要连接传感器：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py --mock
```

启用完整千觉推理面板后，可同时查看深度、标记/切向向量、法向力场及六维合力原始值：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --direct \
  --serial OG001764 \
  --inference
```

界面为每片传感器分别维护滚动曲线：前三个 `ForceResultant` 通道显示为
`F0/F1/F2`，后三个通道显示为 `M0/M1/M2`，曲线包含零线、当前值和自动对称
纵轴。默认显示最近 10 秒，可通过下面的参数调整：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --direct \
  --inference \
  --history-seconds 20
```

目前曲线标记为 `raw`。在 S1 完成传感器坐标系、轴顺序、单位和零偏标定前，
不把前三个通道直接宣称为牛顿，也不把后三个通道直接宣称为牛顿米。

`--inference` 要求 CUDA/cuDNN 动态库已经解析。仪表盘对深度和力场使用逐帧
自适应颜色映射，适合观察变化，不应将画面颜色直接解释为绝对物理量；六维合力
也会明确标记为原始值，其轴定义和单位将在 S1 标定后确认。

录制数据也可使用同一界面回放：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --replay diag_data/xense_raw_001
```

没有桌面环境时，可以验证渲染和生成快照：

```bash
PYTHONPATH=src python examples/07_tactile_viewer.py \
  --mock --headless --frames 10 \
  --snapshot diag_data/tactile_dashboard.png
```

## 左右双传感器

```python
from dm_gripper import DualXenseReader, XenseSensor

left = XenseSensor("LEFT_SERIAL", disable_infer=True)
right = XenseSensor("RIGHT_SERIAL", disable_infer=True)

with DualXenseReader(left, right) as sensors:
    pair = sensors.read_pair()
    print(pair.left.rectify.shape)
    print(pair.right.rectify.shape)
    print(pair.timestamp_delta_ms)
```

S0 的 `read_pair()` 只依次读取两路数据并报告时间差。基于缓冲区的最近邻同步属于 S1，不在本阶段实现。

## 录制与回放

```python
from dm_gripper import MockTactileSensor, TactileRecorder, TactileReplay

with MockTactileSensor() as sensor:
    with TactileRecorder("recording", sensor_id=sensor.sensor_id) as recorder:
        for _ in range(10):
            recorder.record(sensor.read())

with TactileReplay("recording") as replay:
    sample = replay.read()
    print(sample.rectify.shape)
```

真实传感器录制：

```bash
PYTHONPATH=src python examples/06_tactile_monitor.py \
  --serial OG000265 \
  --frames 300 \
  --record diag_data/xense_raw_001
```

录制目录包括：

```text
recording/
├── manifest.json
└── frames/
    ├── 00000000.npz
    ├── 00000001.npz
    └── ...
```

每帧独立、原子写入，不使用 pickle；异常退出时已完成的帧仍可检查。`manifest.json` 的 `complete` 字段可用于判断录制是否正常结束。

## 校零与运行时配置

```python
with XenseSensor("OG000265", disable_infer=True) as sensor:
    # 只能在确认传感面完全无接触时调用。
    sensor.calibrate_no_contact()
    sensor.export_runtime_config("diag_data/runtime")
```

软件不会自动判断物理上是否无接触；该条件必须由调用方确认。

## 错误处理

```python
from dm_gripper import TactileError

try:
    ...
except TactileError as exc:
    print(exc.code.value, str(exc))
```

错误码包括 SDK 不可用、枚举失败、设备不存在、打开失败、未打开、读取失败、无效帧、校零失败和录制失败。

## S0 不包含

- CUDA 推理可用性验收；
- 深度和力输出的物理含义核验；
- 双传感器最近邻同步；
- 接触和滑移检测；
- 触觉恒力控制；
- 任何 DM 电机控制。

## 当前验收结果

2026-08-12 在 `dm_xense` 环境和千觉传感器 `OG001764` 上完成实机验收：

- 成功枚举并打开设备，相机 ID 为 `12`；
- 连续读取 100/100 帧，图像尺寸为 `700 × 400 × 3`，实测约 `57.2 FPS`；
- `Rectify` 与 `TimeStamp` 原始数据链路正常；
- 实机录制、关闭后离线回放正常；
- 监控程序未加载 DM 夹爪模块，也未发送电机命令；
- 无硬件单元测试与仓库现有测试共 20 项全部通过。

设备初始化日志仍会报告 `rgb_bias exceeds threshold`。该警告不阻塞 S0
原始帧读取，但在开展深度、力和接触算法验收前需要完成曝光、白平衡或标定检查。
两片传感器 `OG001764` 和 `OG001765` 已完成双路实机连续采集与可视化验收；
S0 仍只提供依次读取，基于缓冲区的最近邻时间同步留待 S1。
