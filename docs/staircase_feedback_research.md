# 达妙电机 SDK 迁移后反馈曲线阶梯化 — 深度调研报告

> **日期**: 2026-06-14
> **硬件**: DM-J4310-2EC + USB2FDCAN 适配器
> **问题**: 从 `usb_class` Cython 驱动（v0.4.0）迁移到 `dmcan` SDK v1.1.0 后，`tools/diagnose_gripper.py` 采集的电机位置反馈曲线从平滑变为阶梯状
> **调研方法**: 103 个并行搜索代理，21 个来源，99 个声明提取，25 个关键声明经三方对抗验证（20 确认 / 5 否决）

---

## 目录

1. [代码差异分析](#1-代码差异分析)
2. [根因分析](#2-根因分析)
3. [理论背景：量化效应与振荡](#3-理论背景量化效应与振荡)
4. [CAN/CAN-FD 通信层分析](#4-cancan-fd-通信层分析)
5. [解决方案](#5-解决方案)
6. [推荐排查顺序](#6-推荐排查顺序)
7. [CAN 总线调试工具与方法](#7-can-总线调试工具与方法)
8. [参考文献](#8-参考文献)

---

## 1. 代码差异分析

对比 `v0.4.0`（旧 `usb_class`）和 `HEAD`（新 `dmcan` v1.1.0），变更集中在 `src/dm_motor/sdk.py`（commit `a443951`）：

| 维度 | 旧版 usb_class | 新版 dmcan v1.1.0 |
|------|---------------|------------------|
| 底层驱动 | Cython `.so`，`vendor/dm_device_sdk/linux/{arch}/` | pip 包 `dmcan`，Python 封装 |
| 回调注册 | `self._hw.setFrameCallback(lambda val: ...)` | `self._dev.hook_recv_callback(self._on_rx)` |
| 回调签名 | `_on_rx(self, frame)` / `frame.head.id` | `_on_rx(self, device, frame)` / `frame.head.can_id` |
| 帧数据访问 | `frame.data` | `frame.payload`（新增）→ `frame.data`（回退） |
| 初始化延迟 | `time.sleep(0.5)` + `time.sleep(0.2)` = **0.7s** | **无延迟** |
| 发送接口 | `fdcanFrameSend(list, can_id)` | `send_can(ch, can_id, len, bytes, canfd=True, brs=True)` |
| CAN-FD 控制 | 隐式（由构造函数决定） | 显式 `canfd=True, brs=True` |

**编码/解码逻辑完全相同**：位置 16-bit、速度 12-bit、力矩 12-bit，量化步长 `25/65535 ≈ 0.000381 rad`。问题不在协议编解码层。

---

## 2. 根因分析

### 2.1 根因 #1：dmcan SDK 回调帧投递频率/缓冲策略差异（置信度：高）

旧版 `usb_class` 是 Cython 封装的原生 C 驱动，内部有独立的 USB 轮询线程，帧到达后**逐帧即时**触发 `setFrameCallback` 回调。而 `dmcan` v1.1.0 的 `hook_recv_callback` 内部实现不可见（编译分发包），其 USB 接收循环可能存在**帧批量投递**（batch delivery）行为。

**表现机制**：如果 dmcan 内部以较低频率（如 ~60-100Hz）批量投递帧，而诊断工具的采集循环以 200Hz 运行（`rate_hz=200`），则多次 `get_feedback()` 调用会返回 `_latest` 字典中**同一个缓存值**，直到下一批帧到达后才跳变——呈现为阶梯状曲线。

**支撑证据**：

- 社区库 [DM_Control_Python](https://github.com/cmjang/DM_Control_Python) 采用纯同步 send-then-read 模式，完全没有回调，说明达妙 SDK 生态中回调机制实现差异很大（验证: 3-0 确认）
- [FTDI AN232B-04 应用笔记](https://www.ftdichip.com/Documents/AppNotes/AN232B-04_DataLatencyFlow.pdf) 记录了 USB 转串口芯片的 16ms 延迟定时器（latency timer）会导致小包堆积后批量释放 → 产生阶梯伪影（验证: 3-0 确认）
- [Granite Devices 文档](https://granitedevices.com/wiki/FTDI_Linux_USB_latency) 独立确认了相同机制，可通过 Linux sysfs 将延迟从 16ms 降至 1ms（验证: 3-0 确认）

**重要注意**：达妙 USB2FDCAN 适配器使用 **STM32 MCU（VID 0x34B7 / PID 0x6877），不是 FTDI 芯片**，所以 FTDI sysfs 调优不直接适用。但 STM32 的 USB CDC 栈同样以 1ms USB 微帧为单位调度数据，dmcan SDK 内部接收循环的轮询间隔如果大于此值，将产生类似的批量投递效果。

### 2.2 根因 #2：初始化延迟缺失（置信度：中）

旧版代码在 `_UsbClass()` 构造后 sleep 0.5s，在 `setFrameCallback()` 注册后再 sleep 0.2s，确保回调管线完全就绪。新版 `open()` 中 `hook_recv_callback` 注册后无任何延迟即开始通信。

如果 `hook_recv_callback` 的注册是异步生效的（需要内部线程启动），早期帧可能被丢弃或积压，导致回调启动初期频率偏低。

### 2.3 根因 #3：CAN-FD 模式不匹配（置信度：中低）

新版显式传 `canfd=True, brs=True`（比特率切换）。如果电机固件端或总线物理层配置不完全支持 BRS，帧可能被静默降级处理或重传。但这种情况更可能导致通信完全中断或错误率飙升，而非单纯的阶梯化，可能性较低。

---

## 3. 理论背景：量化效应与振荡

### 3.1 编码器量化与极限环振荡（Limit Cycle Oscillation）

**Hasser (2001), Stanford 博士论文** *"The Effects of Displacement Quantization and Zero-Order Hold on the Limit Cycle Behavior of Haptic Knobs"*：

> 极限环振荡幅值与量化步长和采样周期成正比关系：
>
> **A = C · Δθ · Δt**
>
> 其中 A 为振荡幅值，Δθ 为编码器量化步长，Δt 为采样周期，C 为系统相关常数。
>
> **增大编码器分辨率**降低振荡幅值但不改变频率；**增大采样率**降低幅值但增大频率——两个设计参数对极限环的效果在质性上不同。

**验证结果**: 2-1 / 3-0 确认

对 DM4310 的定量分析：位置量化步长 0.000381 rad（约 0.022°），在 200Hz 采样率下理论极限环幅值很小。**如果观察到的阶梯高度远大于 0.000381 rad，说明问题不在编码器量化，而在反馈更新率。**

### 3.2 摩擦导致的阶梯式趋近（Hunting）

**Armstrong-Helouvry, Dupont & Canudas de Wit (1994), Automatica 30(7):1083-1138**（摩擦控制里程碑综述，数千次引用）：

> PID 控制系统中，库仑/Stribeck 摩擦导致积分器在每个"粘滞"（stick）阶段积蓄力矩 → 突破静摩擦 → 滑动（slip）过冲 → 重新粘滞 → 产生逐渐衰减的阶梯状振荡（hunting）。Stribeck 速度弱化效应与积分作用的组合会产生持续的极限环。

**Beerens et al. (2019), Automatica 107:483-492** 在电子显微镜运动平台上实验验证了此现象。

**与本问题的关系**：摩擦 hunting 是物理现象，在旧版 SDK 下同样应该存在。如果旧版曲线是平滑的，说明当前问题**不是**摩擦 hunting，而是反馈数据采集层面的问题。但如果解决了采集问题后曲线中仍然残留小幅度阶梯，则需考虑摩擦补偿（项目中已有 LuGre 摩擦补偿实现）。

**对抗验证否决的声明**："所有 PID 参数组合在有静摩擦时都会产生 hunting"——此声明被 0-3 否决。实际上是否产生 hunting 取决于具体的 Kp/Ki/Kd 比值和摩擦参数，并非所有参数组合都会触发。

### 3.3 12-bit 磁编码器量化噪声

**MDPI Actuators 8(4):71 (2019)**：

> 12-bit 磁编码器（如本体感知驱动器中常用的 AS5047P 等）在高频采样（5kHz）下，量化噪声经微分运算直接注入力矩控制环路，产生可闻电机噪声。基于观测器的速度/角度估计可实现 **13.5 dB 噪声降低**，同时避免等效低通滤波器的大相位延迟，有效提升分辨率至超过物理编码器极限。

**验证结果**: 3-0 / 2-1 确认。独立来源 [mjbots/moteus](https://mjbots.com) 博客报告编码器滤波可降低 6 dB 可闻噪声，[ODrive](https://odriverobotics.com) 文档确认相控电流跟踪噪声现象。

DM4310 使用磁编码器，MIT 协议反馈的 12-bit 速度（分辨率 `60/4095 ≈ 0.0147 rad/s`）和 12-bit 力矩值与此噪声注入机制直接相关。

### 3.4 量化误差的统计特性

**Liberman & Gorbunova (2020), IOP Conf. Series**：

> 编码器量化误差在单个量化区间内服从均匀分布，产生阶梯（step-constant）输出。基于校准的量化误差削减受限于对称误差排除的单量化区间约束。

**验证结果**: 3-0 / 3-0 确认。这是标准量化理论，每本 DSP 教材都有确认。

---

## 4. CAN/CAN-FD 通信层分析

### 4.1 CAN-FD 带宽优势

**来源: [知乎实测报告 — 肥猫机器人](https://zhuanlan.zhihu.com/p/2019711639016977865) + [GitHub 开源基准代码](https://github.com/SOULDE-Studio/USB2FDCAN-Demo-DM)**

| 指标 | 经典 CAN (1 Mbps) | CAN-FD + BRS (5 Mbps) |
|------|-------------------|----------------------|
| 单帧最短时间 | ~125 μs | ~60-62 μs |
| 单电机最大帧率 | ~4000 Hz | ~9248 Hz（3.3% 丢包）|
| 12 电机联控频率 | ~1000 Hz | ~2000 Hz |
| 安全最小帧间隔 | N/A | 160 μs |
| 丢包起始帧间隔 | N/A | 143 μs (7150 Hz) |

**验证结果**: 3-0 / 3-0 / 2-1 确认。数据来自 USB2FDCAN 适配器厂商（有推广性质），但数字内部自洽且有开源代码支持。

### 4.2 USB 层缓冲延迟

USB 主机控制器以 1ms 微帧（USB 2.0 Full Speed）或 125μs 微帧（USB 2.0 High Speed）为调度单位。即使 CAN 总线上帧率很高，USB 层也可能引入额外的批量化延迟：

- **FTDI 芯片**: 默认 16ms latency timer，仅在缓冲区满（64B）或定时器到期时才向主机发送数据 → 有效更新率仅 ~62.5 Hz
- **STM32 CDC**（达妙适配器实际使用）: 无 FTDI latency timer，但 CDC 驱动默认在每个 USB 帧边界（1ms）打包数据。如果 dmcan SDK 内部没有强制 flush 或即时投递，也会产生 1-2ms 粒度的批量化

### 4.3 旧版 vs 新版的关键区别猜想

| 层次 | 旧版 usb_class | 新版 dmcan v1.1.0 |
|------|---------------|------------------|
| USB 轮询 | Cython/C 层独立线程，可能使用 libusb 异步传输 | Python 层轮询，可能使用同步 bulk transfer |
| 帧投递 | 逐帧即时触发 `setFrameCallback` | 可能按轮询周期批量触发 `hook_recv_callback` |
| 线程优先级 | 原生线程，GIL 影响小 | Python 线程，受 GIL 限制 |

---

## 5. 解决方案

### 5.1 诊断：测量实际回调频率（第一步）

在 `_on_rx` 中添加时间戳记录，确认回调的实际触发频率：

```python
# --- 临时诊断代码 ---
# 在 DmDevice 类中添加
_rx_times = []

def _on_rx(self, device, frame):
    self._rx_times.append(time.monotonic())
    cid = frame.head.can_id
    if cid == 0x7FF:
        return
    try:
        fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
    except Exception:
        return
    with self._lock:
        self._latest[cid] = fb

# 采集结束后分析
def print_rx_stats(self):
    if len(self._rx_times) < 2:
        print("回调数据不足")
        return
    dts = [self._rx_times[i] - self._rx_times[i-1]
           for i in range(1, len(self._rx_times))]
    mean_ms = sum(dts) / len(dts) * 1000
    min_ms = min(dts) * 1000
    max_ms = max(dts) * 1000
    freq = 1000.0 / mean_ms if mean_ms > 0 else 0
    print(f"回调统计: {len(self._rx_times)} 帧, "
          f"间隔 mean={mean_ms:.2f}ms min={min_ms:.2f}ms max={max_ms:.2f}ms "
          f"(≈{freq:.0f} Hz)")
    # 检查是否有批量投递特征（连续多帧间隔<0.1ms，之后长间隔）
    burst = sum(1 for d in dts if d < 0.0001)
    if burst > len(dts) * 0.1:
        print(f"  ⚠ 检测到批量投递特征: {burst}/{len(dts)} 帧间隔 <0.1ms")
```

**预期结果**：
- 如果 `mean` ≈ 5ms (200Hz)，说明回调频率正常，问题在其他环节
- 如果 `mean` ≈ 10-20ms (50-100Hz)，确认 dmcan 批量投递，需要修复
- 如果有大量 `<0.1ms` 间隔交替长间隔，确认帧是成批到达的

### 5.2 快速修复：添加初始化延迟

在 `sdk.py` 的 `open()` 方法最后恢复旧版延迟：

```python
self._dev.hook_recv_callback(self._on_rx)
time.sleep(0.5)  # 等待回调管线完全就绪
```

这是最小改动的尝试，如果问题是回调注册后有异步启动延迟，此修复即可生效。

### 5.3 EMA 指数移动平均滤波（简单有效）

在 `_on_rx` 回调中对位置进行 EMA 平滑：

```python
def __init__(self, motor_type=MotorType.DM4310):
    # ... 原有初始化 ...
    self._ema_alpha = 0.4    # 0.3~0.5，越小越平滑但延迟越大
    self._ema_state = {}     # {can_id: {q, dq, tau}}

def _on_rx(self, device, frame):
    cid = frame.head.can_id
    if cid == 0x7FF:
        return
    try:
        fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
    except Exception:
        return

    # EMA 平滑
    a = self._ema_alpha
    if cid in self._ema_state:
        prev = self._ema_state[cid]
        fb["q"]   = a * fb["q"]   + (1 - a) * prev["q"]
        fb["dq"]  = a * fb["dq"]  + (1 - a) * prev["dq"]
        fb["tau"] = a * fb["tau"] + (1 - a) * prev["tau"]
    self._ema_state[cid] = {"q": fb["q"], "dq": fb["dq"], "tau": fb["tau"]}

    with self._lock:
        self._latest[cid] = fb
```

**理论支撑**: Liu, Giusti & Althoff (2022), IEEE OJCSYS 指出移动平均滤波降低量化噪声但引入延迟——存在**平滑性-延迟基本权衡**。EMA 相比等窗口移动平均，相位延迟更小。

**参数选择**:
- `alpha=0.5`: 约 1 帧延迟，适度平滑
- `alpha=0.3`: 约 2 帧延迟，更平滑
- `alpha=0.7`: 接近无滤波，仅轻微平滑

### 5.4 Kalman 滤波器（最优解）

使用恒速运动模型（位置+速度状态），传感器噪声方差由 16-bit 量化步长推导：

```python
class PositionKalman:
    """1D Kalman filter for position estimation from quantized encoder feedback.

    State: [position, velocity]
    Model: constant-velocity (position integrates velocity)
    Reference: Liu, Giusti & Althoff (2022), IEEE OJCSYS, TU Munich
    """

    def __init__(self, dt=0.005, process_noise=1e-4,
                 measurement_noise=None, pmax=12.5):
        self.dt = dt
        # 传感器噪声由量化步长推导: variance = (delta_q)^2 / 12
        # delta_q = 2*pmax / 65535
        if measurement_noise is None:
            delta_q = 2 * pmax / 65535
            measurement_noise = delta_q ** 2 / 12

        self.Q = process_noise   # 过程噪声（加速度不确定性）
        self.R = measurement_noise
        self.x = [0.0, 0.0]     # [pos, vel]
        self.P = [[1.0, 0.0], [0.0, 1.0]]
        self._initialized = False

    def update(self, z_pos):
        if not self._initialized:
            self.x = [z_pos, 0.0]
            self._initialized = True
            return z_pos, 0.0

        dt = self.dt
        q = self.Q

        # --- Predict ---
        x_p = [self.x[0] + self.x[1] * dt, self.x[1]]
        P_p = [
            [self.P[0][0] + dt * (self.P[1][0] + self.P[0][1])
             + dt**2 * self.P[1][1] + q * dt**3 / 3,
             self.P[0][1] + dt * self.P[1][1] + q * dt**2 / 2],
            [self.P[1][0] + dt * self.P[1][1] + q * dt**2 / 2,
             self.P[1][1] + q * dt]
        ]

        # --- Update ---
        S = P_p[0][0] + self.R
        K = [P_p[0][0] / S, P_p[1][0] / S]
        y = z_pos - x_p[0]

        self.x = [x_p[0] + K[0] * y, x_p[1] + K[1] * y]
        self.P = [
            [(1 - K[0]) * P_p[0][0], (1 - K[0]) * P_p[0][1]],
            [P_p[1][0] - K[1] * P_p[0][0], P_p[1][1] - K[1] * P_p[0][1]]
        ]

        return self.x[0], self.x[1]  # (filtered_pos, estimated_vel)
```

使用方式（在 `_on_rx` 中）：

```python
def __init__(self, motor_type=MotorType.DM4310):
    # ... 原有初始化 ...
    self._kalman = {}  # {can_id: PositionKalman}

def _on_rx(self, device, frame):
    cid = frame.head.can_id
    if cid == 0x7FF:
        return
    try:
        fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
    except Exception:
        return

    # Kalman 滤波
    if cid not in self._kalman:
        self._kalman[cid] = PositionKalman(pmax=self.pmax)
    fb["q"], fb["dq"] = self._kalman[cid].update(fb["q"])

    with self._lock:
        self._latest[cid] = fb
```

**优势**: 相比 EMA，Kalman 利用运动模型预测，在反馈更新率低时仍能提供平滑的位置估计，且相位延迟比等效低通滤波器更小（MDPI Actuators 2019 报告 13.5 dB 降噪优势）。

### 5.5 同步 send-then-read 模式（绕过回调机制）

参考社区库 [DM_Control_Python](https://github.com/cmjang/DM_Control_Python) 的设计，发送命令后立即同步读取回复帧，不依赖回调异步投递：

```python
def control_mit_sync(self, can_id, kp, kd, q, dq, tau, timeout_ms=5):
    """发送 MIT 控制帧并同步等待反馈回复。"""
    self.send(can_id + self.MIT_OFFSET,
              encode_mit(kp, kd, q, dq, tau,
                         self.pmax, self.vmax, self.tmax))
    # 同步接收（需确认 dmcan SDK 是否暴露 recv_can 接口）
    frame = self._dev.recv_can(0, timeout_ms)
    if frame:
        fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
        with self._lock:
            self._latest[frame.head.can_id] = fb
        return fb
    return None
```

**注意**: 需要确认 `dmcan` SDK 是否提供同步接收接口（如 `recv_can`）。如果不提供，可考虑在 `hook_recv_callback` 中使用 `threading.Event` 实现同步等待：

```python
def __init__(self, motor_type=MotorType.DM4310):
    # ... 原有初始化 ...
    self._rx_event = threading.Event()
    self._rx_fresh = {}  # {can_id: bool}

def _on_rx(self, device, frame):
    # ... 原有逻辑 ...
    with self._lock:
        self._latest[cid] = fb
        self._rx_fresh[cid] = True
    self._rx_event.set()

def wait_feedback(self, mst_id, timeout_s=0.01):
    """阻塞等待新反馈帧到达。"""
    self._rx_event.clear()
    with self._lock:
        self._rx_fresh[mst_id] = False
    if self._rx_event.wait(timeout=timeout_s):
        with self._lock:
            if self._rx_fresh.get(mst_id):
                return self._latest.get(mst_id)
    return None
```

### 5.6 反馈时间戳标记（辅助诊断 + 防重复读取）

在 `_latest` 中存储时间戳，让采集端能够区分新旧数据：

```python
def _on_rx(self, device, frame):
    cid = frame.head.can_id
    if cid == 0x7FF:
        return
    try:
        fb = decode_feedback(frame, self.pmax, self.vmax, self.tmax)
    except Exception:
        return
    fb["_ts"] = time.monotonic()  # 标记接收时间
    with self._lock:
        self._latest[cid] = fb

def get_feedback(self, mst_id):
    with self._lock:
        return self._latest.get(mst_id)

def get_fresh_feedback(self, mst_id, max_age_s=0.01):
    """仅返回 max_age_s 内到达的新鲜反馈，超时返回 None。"""
    with self._lock:
        fb = self._latest.get(mst_id)
        if fb and (time.monotonic() - fb.get("_ts", 0)) < max_age_s:
            return fb
    return None
```

在 `diagnose_gripper.py` 的 `collect_data` 中配合使用：

```python
def collect_data(dev, label, duration_s, cmd_fn, rate_hz=200):
    data = []
    period = 1.0 / rate_hz
    t0 = time.monotonic()
    last_ts = 0

    while time.monotonic() - t0 < duration_s:
        t = time.monotonic() - t0
        cmd_fn(t)
        fb = dev.get_feedback(MST_ID)
        if fb and fb.get("_ts", 0) > last_ts:  # 仅记录新数据
            last_ts = fb["_ts"]
            data.append({
                "t": round(t, 4),
                "pos": fb["q"],
                "vel": fb["dq"],
                "tau": fb["tau"],
                "err": fb["err"],
            })
        time.sleep(period)
    # ...
```

---

## 6. 推荐排查顺序

```
步骤 1: 运行诊断（方案 5.1）
   ├─ 回调频率 ≈ 200Hz → 回调正常，转步骤 3
   └─ 回调频率 << 200Hz → 确认批量投递，继续步骤 2
            │
步骤 2: 尝试添加初始化延迟（方案 5.2）
   ├─ 解决 → 完成（根因是回调启动延迟）
   └─ 未解决 → dmcan 内部轮询频率低，继续步骤 4
            │
步骤 3: 添加时间戳（方案 5.6），检查是否重复读取同一帧
   ├─ 大量重复读 → get_feedback 读取频率 > 回调更新频率
   │       └─ 使用 get_fresh_feedback 跳过重复 + EMA/Kalman 滤波
   └─ 无重复 → 问题可能在 CAN-FD 模式，尝试 canfd=False
            │
步骤 4: 实施 EMA 滤波（方案 5.3）或 Kalman 滤波（方案 5.4）
   ├─ 曲线平滑 → 完成（长期方案）
   └─ 仍有残留阶梯 → 考虑同步模式（方案 5.5）
            │
步骤 5: 改用同步 send-then-read（方案 5.5）
   └─ 彻底绕过回调机制，每个控制周期保证获取新反馈
```

**最短验证路径**: 先跑方案 5.1 诊断（5分钟） → 根据结果选择 5.2 或 5.3（10分钟）。

---

## 7. CAN 总线调试工具与方法

### 7.1 Linux 原生工具：can-utils

can-utils 是 Linux SocketCAN 生态的标准工具集，几乎所有 CAN 开发者都在用。

```bash
sudo apt install can-utils
```

| 命令 | 用途 | 示例 |
|------|------|------|
| `candump` | 实时抓帧（类似 tcpdump） | `candump can0 -t A` 带绝对时间戳 |
| `cansend` | 手动发送单帧 | `cansend can0 001#FF.FF.FF.FF.FF.FF.FF.FC` |
| `cangen` | 连续生成帧（压力测试） | `cangen can0 -g 1 -I 001 -L 8` |
| `cansniffer` | 按 CAN ID 分组实时高亮变化 | `cansniffer can0 -c` |
| `canfdtest` | CAN-FD 收发回环测试 | `canfdtest can0` |

常用调试命令：

```bash
# 抓帧并存为 ASC 日志
candump can0 -L > motor_debug.asc

# 统计各 CAN ID 的帧率
candump can0 -t A | awk '{print $3}' | sort | uniq -c | sort -rn

# 检测丢帧/错误帧
candump can0,0:0,#FFFFFFFF -e  # 显示错误帧

# 查看 CAN 接口统计（错误计数、总线状态）
ip -s -d link show can0
```

**限制**：达妙 USB2FDCAN 适配器走 USB CDC 私有协议（VID 0x34B7 / PID 0x6877），不注册为 SocketCAN 设备。can-utils 需要配合支持 SocketCAN 的第三方适配器（如 CANable、PEAK PCAN-USB）挂在同一总线上被动监听才能使用。

### 7.2 跨平台 GUI 工具

| 工具 | 平台 | 价格 | 适合场景 |
|------|------|------|---------|
| **SavvyCAN** | Win/Linux/Mac | 免费开源 | 帧查看、DBC 解码、图形化绘制信号曲线、日志回放 |
| **BUSMASTER** | Windows | 免费开源 | 功能全面，支持 CAN-FD，内置脚本引擎 |
| **PCAN-View** | Windows | 免费（配 PEAK 硬件） | PEAK 适配器配套，界面简洁 |
| **CANalyzer** (Vector) | Windows | 商业（数万元） | 汽车行业标准，功能最全 |

**推荐 SavvyCAN**：开源免费，能直接导入 CSV/ASC 日志绘制信号-时间曲线，可以直观对比旧版平滑曲线 vs 新版阶梯曲线。

```bash
# Ubuntu 安装 SavvyCAN
sudo apt install savvycan
# 或从源码编译: https://github.com/collin80/SavvyCAN
```

### 7.3 Python 生态：python-can

python-can 是 Python 的 CAN 统一抽象层，支持数十种适配器：

```bash
pip install python-can
```

可用于独立于 dmcan SDK 的**对照实验**——如果 python-can + 同一适配器（或第二个适配器被动监听）获取的帧率正常，就能确认问题在 dmcan SDK 而非硬件：

```python
import can
import time

# SocketCAN 接口（需要 SocketCAN 兼容适配器）
bus = can.Bus(interface='socketcan', channel='can0', fd=True,
              bitrate=1000000, data_bitrate=5000000)

t0 = time.monotonic()
count = 0
for msg in bus:
    count += 1
    if time.monotonic() - t0 > 5.0:
        break
print(f"5 秒内接收 {count} 帧 → {count/5:.0f} Hz")
```

同样依赖 SocketCAN 驱动，达妙适配器直连不可用，需第二个适配器被动监听。

### 7.4 硬件级调试（物理层/电气层）

当怀疑不是软件问题，而是总线电气质量（信号反射、终端电阻、眼图退化）时：

| 工具 | 价格 | 用途 |
|------|------|------|
| **逻辑分析仪** — Saleae Logic Pro 8 | ~$500 | 抓 CAN_H/CAN_L 差分信号，看位时序、BRS 切换点、ACK 槽 |
| **逻辑分析仪** — DSLogic Plus（国产） | ~$100 | 性价比之选，带 CAN 协议解码 |
| **示波器** — Rigol DS1054Z | ~$400 | 波形质量/眼图，内置 CAN 解码触发 |
| **USB 协议分析仪** — Beagle USB 480 | ~$500 | 分析 USB CDC 层的包调度延迟（定位 SDK 层缓冲问题） |

示波器快速检查 CAN 信号质量：

```
1. 探头接 CAN_H 和 CAN_L（差分测量）
2. 触发条件设为 CAN 帧起始位（SOF）
3. 观察：
   - 显性电平差值应为 ~2V（1.5-3.0V 正常）
   - 隐性电平差值应为 ~0V
   - 边沿上升/下降时间 < 100ns
   - 无明显振铃（终端电阻匹配 120Ω）
```

### 7.5 针对本问题的推荐调试流程

```
                      ┌──────────────────────────┐
                      │  tools/diagnose_callback  │
                      │  _rate.py (方案 5.1)      │
                      └─────────┬────────────────┘
                                │
                   回调频率 < 200Hz?
                      ┌─────┴─────┐
                     是           否
                      │            │
          ┌───────────┴──┐    ┌───┴──────────────┐
          │ 第二适配器验证 │    │ 检查 stale read  │
          │ (方法 A 或 B) │    │ 比例 (脚本自带)   │
          └───────┬──────┘    └───┬──────────────┘
                  │                │
        ┌─────────┴─────────┐     │
        │ 方法 A: SocketCAN │     │
        │  适配器被动监听    │     │
        │  candump -t A     │     │
        │  确认总线帧率正常  │     │
        └─────────┬─────────┘     │
                  │                │
        帧率正常 → 问题在 dmcan SDK
        帧率异常 → 检查硬件/电气层
                       │
              ┌────────┴────────┐
              │ 方法 B: 示波器   │
              │ 看 CAN 波形质量  │
              │ 检查终端电阻/反射│
              └─────────────────┘
```

**方法 A — SocketCAN 适配器被动监听**（推荐，成本低）：

购买一个 SocketCAN 兼容适配器（推荐 CANable ~$30 或 PEAK PCAN-USB ~$250），接到同一 CAN 总线，不发送只监听：

```bash
# 配置 SocketCAN 接口
sudo ip link set can0 type can bitrate 1000000 dbitrate 5000000 fd on
sudo ip link set can0 up

# 被动抓帧，统计达妙电机反馈帧率
candump can0 -t A | grep " 011 " | head -100
# 011 是 MST_ID=0x11 的反馈帧

# 精确测量帧间隔
candump can0 -t d | grep " 011 " | awk '{print $1}' | head -200
# -t d 显示帧间时间差（delta）
```

如果 candump 显示反馈帧稳定在 200Hz（~5ms 间隔），说明电机侧发送正常，问题确认在 dmcan SDK 的回调投递层。

**方法 B — SavvyCAN 图形化对比**：

```bash
# 1. 用旧版 SDK 跑 diagnose_gripper.py，保存 CSV
git stash && git checkout v0.4.0
python tools/diagnose_gripper.py
cp diag_data/hold_kp10_kd3.csv diag_data/old_hold_kp10_kd3.csv
git checkout main && git stash pop

# 2. 用新版 SDK 跑同一测试
python tools/diagnose_gripper.py

# 3. 在 SavvyCAN 中打开两个 CSV，叠加绘制 pos-t 曲线对比
```

---

## 8. 参考文献

### 学术论文

| # | 来源 | 说明 |
|---|------|------|
| 1 | Hasser, C.J. (2001). *The Effects of Displacement Quantization and Zero-Order Hold on the Limit Cycle Behavior of Haptic Knobs*. Stanford University PhD thesis. [PDF](http://www-cdr.stanford.edu/html/Touch/publications/hasser_thesis.pdf) | 编码器量化+ZOH极限环理论，A = C·Δθ·Δt |
| 2 | Armstrong-Helouvry, B., Dupont, P. & Canudas de Wit, C. (1994). *A Survey of Models, Analysis Tools and Compensation Methods for the Control of Machines with Friction*. Automatica 30(7):1083-1138. [Link](https://www.sciencedirect.com/science/article/pii/0005109894902097) | 摩擦控制里程碑综述，hunting 极限环理论 |
| 3 | Beerens, R. et al. (2019). *Reset integral control for improved settling of PID-based motion systems with friction*. Automatica 107:483-492. | 摩擦 hunting 极限环实验验证 |
| 4 | Bisoffi, A. et al. (2020). *Generalized hybrid systems as models for friction-induced limit cycling*. Annual Reviews in Control 49:37-63. | 混合系统框架分析摩擦极限环 |
| 5 | Liu, S., Giusti, A. & Althoff, M. (2022). *A Comparative Study of Velocity Estimation Methods for Robot Manipulators*. IEEE Open Journal of Control Systems. [PDF](https://mediatum.ub.tum.de/doc/1696184/zutledeefijzhrwlbopymfaga.Liu-2022-OJCSYS.pdf) | Kalman/MA/差分速度估计对比，量化噪声方差推导 |
| 6 | MDPI Actuators 8(4):71 (2019). *Speed and Angle Observer for Proprioceptive Actuators*. [Link](https://www.mdpi.com/2076-0825/8/4/71) | 磁编码器量化噪声观测器，13.5 dB 降噪 |
| 7 | Liberman & Gorbunova (2020). *Reduction of quantization error in position encoders*. IOP Conf. Series: Materials Science and Engineering 709:022062. [Link](https://www.researchgate.net/publication/338374051_Reduction_of_quantization_error_in_position_encoders) | 编码器量化误差校准理论 |
| 8 | Seok, S. et al. (2012). *Design Principles for Highly Efficient Quadrupeds and Implementation on the MIT Cheetah Robot*. [PDF](https://fab.cba.mit.edu/classes/865.18/motion/papers/mit-cheetah-actuator.pdf) | MIT 模式阻抗控制原始设计 |

### 技术文档与社区资源

| # | 来源 | 说明 |
|---|------|------|
| 9 | FTDI (2006). AN232B-04: Data Throughput, Latency and Handshaking. [PDF](https://www.ftdichip.com/Documents/AppNotes/AN232B-04_DataLatencyFlow.pdf) | USB 延迟定时器机制（类比参考） |
| 10 | Granite Devices Wiki. FTDI Linux USB Latency. [Link](https://granitedevices.com/wiki/FTDI_Linux_USB_latency) | Linux USB 延迟调优实践 |
| 11 | 知乎: 达妙 CAN-FD 通信带宽实测. [Link](https://zhuanlan.zhihu.com/p/2019711639016977865) | 单电机 9248Hz / 12电机 2000Hz 实测数据 |
| 12 | SOULDE Studio. USB2FDCAN-Demo-DM. [GitHub](https://github.com/SOULDE-Studio/USB2FDCAN-Demo-DM) | 达妙 CAN-FD 带宽基准测试开源代码 |
| 13 | cmjang. DM_Control_Python. [GitHub](https://github.com/cmjang/DM_Control_Python) | 达妙电机社区同步控制库（无回调模式） |
| 14 | Synapticon. Command Smoothing and Interpolation. [Link](https://doc.synapticon.com/node/sw5.1/motion_control/advanced_control_options/command_smoothing_and_interpolation.html) | 工业伺服命令平滑/插值文档 |
| 15 | Kvaser. Comparing CAN Interface Transfer Delays. [Link](https://kvaser.com/developer-blog/comparing-can-interface-transfer-delays/) | CAN 适配器延迟对比基准 |
| 16 | PEAK System Forum. CAN-FD latency discussion. [Link](https://forum.peak-system.com/viewtopic.php?t=3364) | USB-CAN 适配器延迟讨论 |

### 调研统计

| 指标 | 数值 |
|------|------|
| 搜索角度 | 5 |
| 获取来源 | 21 |
| 提取声明 | 99 |
| 对抗验证 | 25（20 确认 / 5 否决） |
| 合成后结论 | 10 |
| 子代理调用 | 103 |
