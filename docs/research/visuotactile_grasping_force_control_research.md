# 视触觉抓取与力控算法、开源项目及千觉光子传感器集成调研

> **更新（2026-08-13）：** 本文保留算法全景和早期选型依据，但其中“完整导纳贯穿
> 全过程”的结论已被需求复核取代。当前正式路线见
> [视触觉力控夹爪路线重规划](./tactile_force_gripper_roadmap.md)。

> 调研日期：2026-08-11
> 目标平台：DM 电机平行夹爪 + 千觉机器人光子触觉传感器
> 文档性质：技术选型与后续实现依据，不包含未经实机验证的控制参数

## 1. 结论先行

对当前夹爪，最合适的第一版不是直接训练端到端视触觉策略，而是先利用千觉 SDK 已提供的物理量，完成一个确定性、可测试、可回退的触觉闭环：

1. 用纯位置模式快速接近物体；
2. 由两侧传感器的接触面积、法向力和深度共同确认接触；
3. 使用连续导纳将位置速度与触觉力反馈平滑融合，不在接触时切换控制器；
4. 使用在线接触刚度和下一拍力预测连续减速，根据滑移概率连续调整目标力；
5. 始终受最大触觉力、最大电机力矩、软闭合位置、硬开口位置和数据超时保护约束。

千觉光子不是只能提供原始相机图像的传感器。官方 SDK 已提供校正图、差分图、深度、切向位移、三维力分布、六维合力、三维网格形变和传感器时间戳。因此，第一版应优先采用 `ForceResultant + Force + Marker2D + Depth`，避免重复训练已有的底层力估计模型。[光子产品页](https://xenserobotics.com/product/367/detail/9) [XenseSDK API](https://xensesdk-cn.readthedocs.io/zh-cn/latest/XenseSDK/usr/methodList.html)

推荐分四个阶段推进：

| 阶段 | 能力 | 是否需要训练 | 优先级 |
| --- | --- | --- | --- |
| P0 | 双传感器采集、同步、零点、回放、数据质量监控 | 否 | 最高 |
| P1 | 连续导纳力位融合、预测约束、滑移增力、安全监督 | 否 | 最高 |
| P2 | 夹持力标定、双指平衡、脆弱物体和变载荷抓取 | 少量参数辨识 | 高 |
| P3 | 学习型滑移、抓取稳定性、触觉表示和视触觉策略 | 是 | 中 |

不建议第一版直接采用 Sparsh、AnyTouch、扩散策略或强化学习控制电机。这些项目适合后续提高泛化能力，但无法替代零点、力标定、实时性、限位、超时和故障回退等工程基础。

## 2. 调研范围与边界

本调研覆盖以下几类算法：

- 视触觉信号处理：参考帧差分、标记跟踪、光流、光度立体、深度和形变场重建；
- 触觉状态估计：接触检测、接触区域、接触中心、法向力、切向力、六维力/力矩、滑移、物体属性；
- 抓取控制：接触触发、恒力控制、滑移反射、最小夹持力、自适应抓取和抓取稳定性判断；
- 触觉伺服：基于触觉图像、触觉特征、接触位姿和剪切力的闭环控制；
- 视触觉融合：早期融合、后期融合、跨模态对齐、Transformer、自监督表示；
- 学习控制：模仿学习、扩散策略、强化学习、慢规划—快触觉反射结构；
- 仿真与数据：TACTO、Tactile Gym、TacSL、ManiFeel、UniVTAC 等。

“所有相关算法”在持续更新的研究领域中无法按论文逐篇穷尽，因此本文采用“完整方法分类 + 代表性一手论文 + 可复用官方代码库”的方式覆盖主流路线。信息截止到 2026-08-11，引用优先使用论文原文、作者项目页、官方文档和原始 GitHub 仓库。较完整的领域脉络可进一步参考综述 [When Vision Meets Touch](https://arxiv.org/abs/2406.12226) 和 [A comprehensive review of robot intelligent grasping based on tactile perception](https://www.sciencedirect.com/science/article/pii/S0736584524000796)。

## 3. 千觉光子传感器能力核验

### 3.1 官方硬件参数

根据千觉官方产品页，光子触觉传感器为夹爪型楔形平面传感器，关键参数如下：[官方产品页](https://xenserobotics.com/product/367/detail/9)

| 参数 | 官方值 | 对本项目的含义 |
| --- | --- | --- |
| 感知面积 | 17.5 × 29.5 mm | 需要确认与当前指面及目标物体接触范围是否匹配 |
| 外形尺寸 | 52.8 × 27 × 22 mm | 两片安装后会显著改变有效最大开口和闭合几何 |
| 柔性层厚度 | 2–5 mm | 需确认实际出货版本，控制最大压入量 |
| 采样频率 | 30–150 Hz | 足够作为夹爪力控外环；具体档位和分辨率组合需实测 |
| 通信 | UVC | Linux 下通常表现为视频设备；双传感器需验证 USB 带宽和设备枚举稳定性 |
| 空间分辨率 | 0.03 mm | 适合接触形貌、边缘和接触中心估计 |
| 变形场精度 | 0.06 mm | 可用于滑移和剪切变化检测 |
| 合力精度 | 0.02 N（官方标称） | 不能直接视为安装后的系统精度，仍需用标准力传感器验证 |
| 感知模态 | 三维形貌、纹理、六维合力、三维分布力、滑移、运动追踪 | 可直接覆盖第一版接触、力和滑移反馈需求 |

产品页中的带星号指标可能受工作模式、帧率、柔性层和标定条件影响，正式控制参数必须以到货型号、序列号和实测结果为准。

### 3.2 XenseSDK 可直接获取的数据

`Sensor.selectSensorInfo(...)` 支持在同一次调用中请求多种输出；官方明确建议同帧一起获取，以保证时间一致性并减少重复计算。[XenseSDK API](https://github.com/XenseRobotics/xensesdk#2-selectsensorinfo-%E6%96%B9%E6%B3%95)

| 输出 | 官方形状 | 已说明单位 | 建议用途 |
| --- | --- | --- | --- |
| `Rectify` | `(700, 400, 3)` | BGR 图像 | 原始存档、可视化、后续学习模型 |
| `Difference` | `(700, 400, 3)` | BGR 图像 | 接触检测、接触区域、质量检查 |
| `Depth` | `(700, 400)` | mm | 压入深度、形貌、接触面积 |
| `Marker2D` | `(26, 14, 2)` | 文档未给出数值单位 | 切向位移、滑移和剪切趋势 |
| `Force` | `(35, 20, 3)` | 文档未明确各轴单位/方向 | 三维分布力、接触不均匀度 |
| `ForceNorm` | `(35, 20, 3)` | 文档未明确各轴定义 | 法向力场；需以实机返回和厂商说明为准 |
| `ForceResultant` | `(6,)` | 文档未明确分量顺序、坐标系和单位 | 六维合力；接入闭环前必须核验定义 |
| `Mesh3D` / `Mesh3DInit` | `(35, 20, 3)` | 文档未明确 | 当前与初始三维网格 |
| `Mesh3DFlow` | `(35, 20, 3)` | 文档未明确 | 三维形变、剪切和滑移特征 |
| `TimeStamp` | 标量 | s | 双传感器对齐、延迟测量、数据回放 |

重要限制：官方网页虽然给出了数组形状，但没有完整说明 `ForceResultant` 的 `[Fx,Fy,Fz,Mx,My,Mz]` 顺序、传感器坐标系方向、力与力矩单位，也没有说明 `ForceNorm` 为什么仍为三通道。以上信息在进入闭环前必须通过厂商文档、简单方向加载实验或标准六维力传感器逐项确认，不能凭名称猜测。

### 3.3 安装与运行环境

官方安装页推荐 Python 3.9/3.10，并说明 GPU 推理依赖 `onnxruntime_gpu`、CUDA 和 cuDNN；2.0 以后支持 `xensesdk`、`xensesdk[viz]`、`xensesdk[onnx]`、`xensesdk[full]` 等安装项。[安装文档](https://xensesdk-cn.readthedocs.io/zh-cn/latest/XenseSDK/usr/Installation.html)

截至调研日期，PyPI 最新可见版本为 2.1.2，并提供 CPython 3.9、3.10 和部分 3.12 的 Linux/Windows 二进制 wheel，以及 x86-64/ARM64 的部分组合；PyPI 页面没有源码分发包。PyPI 元数据标注 MIT，但 GitHub 仓库主要是文档与示例，因此正式产品若要重新分发 wheel、模型或运行时文件，仍应向千觉确认交付授权范围。[PyPI: xensesdk](https://pypi.org/project/xensesdk/)

建议第一版固定精确版本和 wheel 哈希，不使用无上限的 `xensesdk>=...`。GPU、CUDA、cuDNN 和 `LD_LIBRARY_PATH` 可能与电机厂商二进制库产生环境耦合，因此建议触觉采集/推理与 DM 电机控制分进程运行，通过本机 IPC 交换结构化数据。这个建议是基于依赖隔离和故障域控制的工程判断，不是千觉官方强制要求。

### 3.4 零点、离线回放和数据保存

- `calibrateSensor()` 必须在无接触时调用；
- `exportRuntimeConfig()` 可以导出当前传感器运行时配置；
- `createSolver(runtime_path)` 可以在离线数据上复算 `Depth`、`Force` 和 `Difference`；
- SDK 示例采用 30 Hz 采集，但这只是示例设置，不代表光子硬件只能运行 30 Hz；
- 原始校正图和对应的 runtime 配置必须一起归档，否则后续算法升级时无法可靠复算同一批数据。

以上能力见 [XenseSDK 数据采集与处理](https://xensesdk-cn.readthedocs.io/zh-cn/latest/XenseSDK/usr/data_collection_process.html) 和 [官方 GitHub 示例](https://github.com/XenseRobotics/xensesdk)。

## 4. 视触觉抓取算法全景

### 4.1 底层信号与形变恢复

#### A. 参考帧差分

用无接触图像 `I0` 与当前图像 `It` 的差异估计是否接触、接触区域和接触强度。常见指标包括像素 L1/L2、SSIM、颜色差、分割后面积和最大深度。

优点是确定性强、无需训练；缺点是受温漂、光照、柔性层老化和零点漂移影响。适合作为接触检测的一路证据，不应单独作为物理力值。

#### B. 标记点检测、匹配和光流

从当前帧提取标记中心，与参考网格或前一帧匹配，得到二维/三维位移场。可用最近邻、匈牙利匹配、稠密/稀疏光流、相关匹配和学习型跟踪器。

主要特征包括：

- 平均位移：整体剪切趋势；
- 位移散度：局部压缩/拉伸；
- 旋度：扭转趋势；
- 位移速度和加速度：滑移瞬态；
- 空间方差、熵和局部不一致性：部分滑移或接触边界变化。

千觉 SDK 已提供 `Marker2D` 和 `Mesh3DFlow`，第一版没有必要重写标记跟踪器。

#### C. 光度立体、深度和三维形貌

GelSight 类传感器常通过彩色照明、反射模型或学习模型从图像恢复表面法向，再积分得到深度。也可直接用 CNN/Transformer 估计深度或形变。深度可进一步计算接触面积、压入量、局部曲率、边缘方向、表面纹理和目标几何。

光子 SDK 直接输出 `Depth`、`Mesh3D` 和 `Mesh3DFlow`，优先使用官方标定结果，并保留原始图供质量追溯。

#### D. 形变到力的映射

主要路线包括：

1. 线性/多项式标定：从平均位移、接触面积和压入深度回归合力；
2. 弹性体模型或有限元逆解：由形变、材料参数和边界条件恢复分布力；
3. CNN/GNN/Transformer：由图像、深度或位移场回归三维力场；
4. 自监督/预训练编码器 + 小型回归头：减少新传感器标注量；
5. 物理约束学习：在损失中加入平衡、连续性、摩擦锥或力矩一致性。

[Minsight](https://github.com/martius-lab/Minsight-sensor) 展示了从视触觉图像输出高分辨率三维力场并用于闭环力控的完整思路；[Sparsh](https://github.com/facebookresearch/sparsh) 则发布了由 ATI Nano17 提供真值的法向/切向力数据和下游训练代码。对光子而言，官方已输出力场，因此更重要的是验证和系统级再标定，而不是从零训练力估计。

### 4.2 接触检测

可用方法从简单到复杂依次为：

- `ForceResultant` 法向力阈值；
- 深度最大值/均值和接触面积阈值；
- 差分图 SSIM 或像素差阈值；
- 标记位移能量阈值；
- 多信号投票或概率融合；
- CNN/时序模型预测 `no-contact / contact / release / collision`。

建议使用带迟滞的多证据状态机：

```text
enter_contact = Fn > F_enter
                AND contact_area > A_enter
                AND quality_ok

leave_contact = Fn < F_leave
                OR contact_area < A_leave

其中 F_leave < F_enter，A_leave < A_enter
```

这样可以减少零点噪声导致的模式来回切换。接触事件学习能够进一步处理复杂动态；CoRL 论文使用 6,650 段触觉序列训练接触/滑移事件模型，并报告其闭环系统相对开环显著提高抓取成功率。[Towards Learning to Detect and Predict Contact Events](https://proceedings.mlr.press/v100/zhang20b.html)

### 4.3 滑移检测

滑移应区分三个层次：

1. **初始/局部滑移**：接触斑内部分区域开始相对运动，最适合提前增力；
2. **整体滑移**：物体相对夹爪持续运动；
3. **脱落**：接触面积和法向力突然下降。

主要算法：

- 标记位移速度、方向一致性和高频能量；
- 切向合力突变、`||Ft|| / (Fn + ε)` 摩擦利用率；
- 接触区域中心移动、面积和深度变化；
- 力场的空间不均匀度或熵；
- RGB/差分图的 CNN 二分类；
- CNN-LSTM、TCN、3D CNN、Video Transformer 等时序分类；
- 多模态融合：触觉 + 外部视觉 + 电机位置/速度/力矩。

[Learning to Detect Slip through Tactile Estimation of the Contact Force Field and its Entropy](https://arxiv.org/abs/2303.00935) 直接从 GelSight Mini 力场及其不均匀性构造滑移特征，并在动态操控中闭环防滑；[Slip Detection with Combined Tactile and Visual Information](https://arxiv.org/abs/1802.10153) 则研究了外部视觉与 GelSight 的联合滑移分类。

第一版建议采用可解释的组合指标：

```text
rho       = norm(Ft) / (max(Fn, Fn_epsilon))
marker_v  = temporal_norm(Marker2D[t] - Marker2D[t-1]) / dt
patch_v   = norm(contact_centroid[t] - contact_centroid[t-1]) / dt

slip_warn = hysteresis(
    rho > rho_high OR
    marker_v > marker_v_high OR
    patch_v > patch_v_high
)
```

阈值不能跨传感器或物体直接照搬，必须在不同材料、重量、曲率和外部扰动下标定。后续再用时序模型融合这些特征和原始图像。

### 4.4 抓取稳定性与结果预测

典型问题是预测当前抓取能否在抬升或受扰动后保持。输入可以是抓取前 RGB、接触后的双指触觉图、力场、电机状态和短时间序列。

常见算法包括：

- 二分类/概率模型：稳定或失败；
- 失败类型分类：空抓、偏抓、滑移、过力、碰撞；
- 抓取质量回归；
- 重抓策略：根据接触中心和双指不平衡改变抓取位置；
- 不确定性估计：置信度低时降低抬升速度或重新抓取。

[The Feeling of Success](https://sites.google.com/view/the-feeling-of-success) 使用两指 GelSight 收集了超过 9,000 次抓取，并公开了[代码](https://github.com/robertocalandra/the-feeling-of-success)与数据；其核心价值是证明触觉可以显著改善对未知物体抓取结果的判断。对当前夹爪，P1 阶段不必训练该模型，但应从第一天起保存可用于未来稳定性分类的完整数据。

### 4.5 触觉伺服

触觉伺服与视觉伺服类似：从触觉图或触觉特征构造误差，再将误差映射为传感器/机器人运动。

#### 基于特征的触觉伺服

特征向量可包含接触中心、接触力、边缘角度和接触面积。RSS 2013 的经典框架用 PID 和投影矩阵选择需要控制的触觉分量，可完成接触位置、接触力、边缘跟踪和物体探索。[A Control Framework for Tactile Servoing](https://roboticsproceedings.org/rss09/p45.pdf)

#### 基于位姿的触觉伺服（PBTS）

由模型从触觉图估计传感器相对局部表面的位姿，将位姿误差直接放入控制环。PBTS 使用 CNN 学习接触位姿，并通过对剪切扰动鲁棒的训练实现未知表面跟踪。[Pose-Based Tactile Servoing](https://arxiv.org/abs/2012.02504)

#### 图结构触觉伺服

[Tac-VGNN](https://github.com/Neo-manchester/Tac-VGNN) 把标记点作为图节点，用 Delaunay/Voronoi 特征描述标记空间关系，回归接触深度与滚转角，适合标记型传感器的表面跟踪。其仓库主要提供感知模型与数据处理，README 指向的完整 PBTS 控制仓库链接目前已失效，因此不能视为开箱即用的完整控制栈。

#### 剪切力触觉伺服

把切向力或剪切变化作为反馈，保持接触或对抗外部扰动。[Shear-based Grasp Control](https://arxiv.org/abs/2503.17501) 使用异步多传感器感知和力反馈调节抓取，展示了变载荷纸杯等脆弱物体。其思想对双指光子夹爪非常直接：先建立轻接触，再根据剪切变化增加夹持力，而不是一开始使用固定大力。

### 4.6 力控、阻抗和力位混合

需要区分四种容易混淆的控制方式：

| 控制方式 | 反馈量 | 输出 | 对当前系统的用途 |
| --- | --- | --- | --- |
| 电机力矩控制 | 电机内部状态 | 目标电机力矩 | 快速内环，但电机力矩不等于指面接触力 |
| 限力位置控制 | 位置误差 + 电机力矩上限 | 向目标位置运动 | 防止堵转过力，但不保持指定触觉力 |
| 触觉恒力控制 | 光子测得的 `Fn` | 电机力矩或微小位置增量 | 真正保持物理夹持力 |
| 阻抗/导纳控制 | 触觉力、位姿及速度 | 期望运动或力矩 | 接触丰富任务、顺应和表面跟踪 |

当前 SDK 的 `set_position(percent, force_limit=...)` 是“目标位置 + 电机力矩上限”，不是基于光子传感器的外部恒力控制；`set_torque()` 才能作为触觉力外环的执行入口。[当前高层 API](../../src/dm_gripper/api/client.py) [当前 200 Hz 控制循环](../../src/dm_gripper/adapters/dm_motor/controller.py)

建议新增真正的触觉力模式，而不是改变现有 API 语义：

```python
controller.grasp_tactile(
    target_opening_pct=20.0,
    target_force_n=2.0,
    max_force_n=4.0,
    max_close_speed_pct_s=20.0,
    adaptive_slip=True,
    timeout_s=5.0,
)
```

纯 PI 可以作为“已经建立稳定接触”后的对比基线：

```text
e[k]       = F_target[k] - F_normal_filtered[k]
integral   = clamp(integral + e[k] * dt, I_min, I_max)
tau_raw    = tau_feedforward + Kp * e[k] + Ki * integral
tau_cmd    = rate_limit(clamp(tau_raw, tau_release_max, tau_close_max))
```

但它不是本项目最终选定的自由空间—接触一体化控制器。若用于 A/B 基线，至少必须具备：

- 力反馈低通，但不能把滑移瞬态一起滤掉；
- 死区和迟滞，防止在 0.02 N 量级噪声附近振荡；
- 积分抗饱和；
- 力矩变化率限制；
- 电机位置软限位和现有开口硬保护；
- 触觉数据超时后禁止继续加力；
- 最大法向力、最大切向力、最大压入深度三重限制；
- 在未接触状态禁止直接进入大力矩恒力模式。

### 4.7 视触觉融合与学习策略

#### 早期融合

把外部 RGB、触觉 RGB、深度和力场在输入级拼接。实现简单，但不同空间坐标和频率会导致对齐困难。

#### 后期融合

每种模态分别编码，再拼接或加权融合。适合第一版抓取稳定性分类，也便于单模态失效时降级。

#### 跨模态注意力/Transformer

用 cross-attention 建模视觉目标、机器人状态与触觉接触之间的关系。适合插接、擦拭、剥皮、柔性物体等接触丰富任务，但数据量和同步质量要求高。

#### 自监督触觉表示

[Sparsh](https://github.com/facebookresearch/sparsh) 提供自监督触觉编码器及力、滑移、位姿等下游任务；[AnyTouch](https://github.com/GeWu-Lab/AnyTouch) 和 [AnyTouch 2](https://github.com/GeWu-Lab/AnyTouch2) 面向多种光学触觉传感器的静态/动态统一表示。它们不能直接保证迁移到光子：传感器颜色、光学结构、柔性层、分辨率和输出语义不同，至少需要光子背景图、预处理适配和少量标注微调。

#### 慢规划 + 快触觉反射

[Reactive Diffusion Policy](https://reactive-diffusion-policy.github.io/) 使用慢速潜变量扩散策略生成动作块，再由快速触觉/力策略在动作块执行期间做闭环修正。这一结构比“每帧重新跑大模型”更符合真实控制系统，也与本项目推荐的多速率结构一致：高层策略负责目标和轨迹，确定性触觉控制器负责快速安全反应。

[T-Rex](https://github.com/ZhuoyangLiu2005/T-Rex) 进一步展示了慢动作推理与高频触觉修正分频运行的方向，但其目标是多指灵巧手和大规模 VLA，当前双指夹爪不应直接照搬整个系统。

## 5. 针对当前 DM 夹爪的推荐控制方案

### 5.1 必须使用双传感器

单侧光子可以完成接触、力估计和滑移原型，但正式夹持建议左右各一片，原因包括：

- 判断是否两指都接触，避免单边顶推物体；
- 比较左右法向力，识别偏心或倾斜抓取；
- 用两个接触中心估计物体在夹爪内的姿态变化；
- 任一侧接触面积过小或接近边缘时触发重新抓取；
- 对脆弱物体使用 `max(Fn_left, Fn_right)` 做过力保护，用 `min(...)` 判断抓取是否稳定。

两路 UVC 数据不一定硬件同步，应用层应依据 `TimeStamp` 做最近邻配对，并记录左右时间差。若时间差超过允许阈值，不能用两帧直接计算瞬时力差。

### 5.2 推荐连续力位融合控制

当前夹爪只有一个闭合自由度，位置和法向力位于同一方向，不能用经典选择矩阵在这个
方向同时独立控制精确位置和精确力。推荐使用连续触觉导纳：位置轨迹生成自由空间闭合
速度，力误差通过虚拟质量—阻尼生成柔顺速度，再按连续接触置信度平滑融合。

```text
v_pos     = clamp(Kx * (x_goal - x), 0, v_fast)
c_brake   = smooth_max(c_left, c_right)
c_both    = smooth_min(c_left, c_right)
F_control = (1 - c_both) * F_safe + c_both * F_grip
M dv_f/dt + D v_f = w * (F_target - F_control)
w         = smoothstep(c_brake)
v_mix     = (1 - w) * v_pos + v_f
v_limit   = v_contact + (v_fast - v_contact) * (1 - w)^p
```

全过程运行同一条控制律：无接触时自然快速闭合，接触置信度上升时连续减速，达到目标力
时速度自然收敛到零。正常速度不再由 `FAST_APPROACH`、`CONTACT_APPROACH` 和
`FORCE_HOLD` 状态跳转决定。

### 5.3 “又快又能力位融合”的实现方式

触觉延迟和物体刚度决定了只靠当前力反馈可能来不及制动。应在接触后在线估计局部刚度，
预测下一拍单指力，并在刚度未知阶段使用保守上界，再用一维约束优化器把名义速度投影到满足速度、加速度、位置、左右
单指最大力和最大压入深度的可行区间。硬物体会因估计刚度高而更早减速，软物体仍能
保持较高闭合速度。

详细控制律、约束和验收指标见
[连续触觉力位融合控制方案](../architecture/continuous_tactile_force_position_control.md)。光子
30–150 Hz 对应单帧约 6.7–33.3 ms，应使用能稳定运行且满足 USB/GPU 预算的最高模式，
并测量从真实接触到 DM 命令生效的端到端延迟。

### 5.4 双指力的控制量

建议同时维护以下量：

```text
F_grip     = 0.5 * (Fn_left + Fn_right)
F_balance  = Fn_left - Fn_right
F_safe     = max(Fn_left, Fn_right)
F_stable   = min(Fn_left, Fn_right)
```

- 单侧接触阶段用 `F_safe` 制动，两侧接触置信度提高后连续过渡到 `F_grip`；
- 用 `F_safe` 做脆弱物体过力保护；
- 用 `F_stable` 判断两边是否都有足够接触；
- 当前单电机平行夹爪无法独立调左右力，因此 `F_balance` 主要用于识别偏心、降低速度、调整机械臂姿态或触发重抓，不能仅靠夹爪一个自由度消除。

### 5.5 滑移自适应最小夹持力

固定大力会损坏脆弱物体，固定小力又容易滑移。推荐维持“刚好不滑”的最小稳定力：

```text
d(F_target)/dt = K_up * slip_probability
                 - K_down * (1 - slip_probability) * stable_confidence

F_min <= F_target <= F_object_max
```

滑移概率升高时连续增力，稳定后连续回落，不通过恢复状态阶跃修改目标力。若同时出现
接触面积骤降和大幅切向位移，安全监督仍可触发快速制动。每类物体可通过上层任务给出
`F_min` 和 `F_object_max`，未知物体使用保守默认值。

## 6. 软件架构建议

### 6.1 多速率、分进程结构

```text
High-level application / ForceFlow              5–20 Hz
                |
                v
Continuous tactile admittance + safety guard   50–100 Hz or frame-triggered
        |                         ^
        v                         |
DM torque/position controller  <--+--> Tactile fusion/filter
200 Hz                              30–150 Hz
        |                               ^
        v                               |
DM-FDCAN motor                    Xense acquisition/inference
```

建议进程划分：

1. `xense_tactile_service`：拥有两片光子设备，完成采集、官方推理、零点、质量判断和时间戳；
2. `dm_gripper_service`：拥有 DM-FDCAN，保持现有 200 Hz 电机循环和硬安全；
3. `tactile_grasp_controller`：融合左右触觉，运行连续导纳、约束参考调节、滑移目标力自适应和安全监督；
4. 上层应用只发送 `grasp/release/set_force`，不直接连续写电机力矩。

推荐使用 Unix domain socket、共享内存或 ROS 2 loaned message 传递低维力/状态；原始图像另走共享内存或录制通道，避免每帧序列化大数组阻塞控制消息。

### 6.2 数据结构

```python
@dataclass(frozen=True)
class TactileSample:
    sensor_id: str
    sensor_timestamp_s: float
    host_timestamp_ns: int
    frame_seq: int
    wrench: np.ndarray          # shape (6,), 轴序/单位确认后才能使用
    force_field: np.ndarray     # shape (35, 20, 3)
    depth: np.ndarray           # shape (700, 400), mm
    marker_2d: np.ndarray       # shape (26, 14, 2)
    contact_area_mm2: float
    contact_centroid_px: tuple[float, float]
    quality: float
    calibrated: bool

@dataclass(frozen=True)
class GraspTactileState:
    state: str
    target_force_n: float
    left_force_n: float
    right_force_n: float
    slip_probability: float
    tactile_age_ms: float
    motor_position_pct: float
    motor_torque_nm: float
    fault: str | None
```

坐标系、力单位、力矩单位、时间基准和有效位掩码必须写入接口定义，不能只传一个没有语义的六元素数组。

### 6.3 建议新增的 SDK API

```python
gripper.connect_tactile(
    left_serial=...,
    right_serial=...,
    config_path="tactile_control.json",
)

result = gripper.grasp_tactile(
    target_opening_pct=20.0,
    target_force_n=2.0,
    max_force_n=4.0,
    max_close_speed_pct_s=20.0,
    adaptive_slip=True,
    timeout_s=5.0,
)

gripper.set_grasp_force(2.5)
state = gripper.get_tactile_state()
gripper.release_tactile(open_to_pct=100.0)
```

现有 `set_position()`、`set_torque()` 和不带传感器的力矩限幅模式应保持兼容。新 API 应在没有触觉服务或触觉数据失效时明确报错，不应静默退化成大力矩闭合。

### 6.4 看门狗与降级

触觉数据超时阈值建议与实际帧率绑定，例如：

```text
T_stale = max(3 / measured_fps, 50 ms)
```

若超过 `T_stale`：

- 禁止继续增加闭合力矩；
- 按设定斜率降到安全保持力或零力矩；
- 对悬空负载可进入保守保持并通知上层立即放置，不能直接松手；
- 记录故障原因、最后有效时间戳、力和电机状态；
- 恢复数据后不自动继续闭合，除非上层重新授权并通过安全监督检查。

## 7. 机械与标定风险

### 7.1 安装传感器后不要沿用原“机械全闭”行为

这是本项目最重要的硬件安全项。

安装两片光子后，夹爪 0% 位置可能先让两片柔性层互相接触，而不是让原机械结构到达闭合硬限位。若继续执行原来的机械闭合标定、堵转寻零或无传感器纯位置 0% 命令，可能长期压缩甚至损伤柔性层。

正确做法：

- 保留电机机械坐标和开口硬限位；
- 新增 `tactile_soft_close_limit`，位于两片柔性层轻触之前或允许的最小压缩位置；
- 安装传感器后重新测量“有效指间距—电机角度”关系，但不要通过互相挤压传感器来寻找机械零位；
- 任何纯位置闭合命令都必须受触觉软闭合限位保护；
- 自动重新标定必须有“未安装传感器的工装状态”或专用机械挡块确认。

### 7.2 力标定

即使 XenseSDK 已输出力，也应完成系统级验证：

1. 单传感器使用标准测力计或六维 F/T 传感器，逐轴加载；
2. 覆盖不同接触位置、压头大小、曲率、加载速度和保持时间；
3. 测量上升/下降迟滞、重复性、漂移、温漂和零点恢复；
4. 双指夹持标准测力计，验证左右传感器与真实夹持力关系；
5. 标定电机力矩到指面法向力的映射，仅作为前馈，实际闭环仍以触觉力为准。

力标定数据应包含原始图、SDK 力场、六维合力、电机角度、速度、力矩、标准传感器真值和统一时间戳。

### 7.3 柔性层和接触质量

需要监控：

- 接触斑是否触及感知区边缘；
- 是否存在尖锐物体、高温、油污或颗粒；
- 柔性层是否永久变形、磨损或脱层；
- 参考帧是否随温度和使用时间漂移；
- 固定螺钉和线缆是否把非接触应力传入传感面。

零点校准只应在夹爪张开、两侧完全无接触、振动较小且图像质量合格时执行。

## 8. 开源项目清单与复用建议

许可证结论仅用于技术初筛，不构成法律意见；正式合入商业代码前应再次检查目标 commit 的 `LICENSE`、模型权重和数据集各自条款。

### 8.1 与当前项目最直接相关

| 项目 | 内容 | 许可证/状态 | 当前项目建议 |
| --- | --- | --- | --- |
| [XenseRobotics/xensesdk](https://github.com/XenseRobotics/xensesdk) | 千觉官方安装、API 和示例；PyPI 提供二进制 SDK | PyPI 元数据 MIT；GitHub 未见完整 SDK 源码 | **直接使用**，锁版本；分发权向厂商确认 |
| [martius-lab/Minsight-sensor](https://github.com/martius-lab/Minsight-sensor) | 三维力场估计、标定、闭环力控示例思路 | MIT | **重点借鉴**力场标定和控制实验设计 |
| [personalrobotics/gelslight_tracking](https://github.com/personalrobotics/gelslight_tracking) | 标记跟踪、ROS wrench 发布、用 F/T 标定触觉力 | MIT；栈较旧，含 ROS/Python 2 历史代码 | 借鉴特征和标定流程，不直接移植 |
| [Neo-manchester/Tac-VGNN](https://github.com/Neo-manchester/Tac-VGNN) | 标记点 Voronoi/GNN 接触位姿估计 | Apache-2.0；Python 3.8/旧 PyTorch；控制链接失效 | P3 表面跟踪研究，非 P1 力控依赖 |
| [robertocalandra/the-feeling-of-success](https://github.com/robertocalandra/the-feeling-of-success) | 双指触觉抓取结果数据和代码 | MIT；旧 TensorFlow/ROS 栈 | 借鉴数据字段、标签和重抓逻辑 |
| [facebookresearch/sparsh](https://github.com/facebookresearch/sparsh) | 自监督触觉编码器；力、滑移、位姿、抓取稳定性任务 | **CC BY-NC 4.0，非商业** | 研究和基准可用；正式产品不得直接合入，除非另获授权 |
| [GeWu-Lab/AnyTouch](https://github.com/GeWu-Lab/AnyTouch) | 多传感器静态/动态统一触觉表示 | MIT | P3 可用光子数据微调，优先于从零预训练 |
| [GeWu-Lab/AnyTouch2](https://github.com/GeWu-Lab/AnyTouch2) | 动态触觉、滑移和力下游任务 | MIT；实机/快速入门仍有待办项 | 跟踪发展，不作为首版依赖 |

### 8.2 控制策略与端到端学习

| 项目 | 内容 | 许可证/状态 | 当前项目建议 |
| --- | --- | --- | --- |
| [reactive_diffusion_policy](https://github.com/xiaoxiaoxh/reactive_diffusion_policy) | Flexiv 实机、慢速视觉策略 + 快速触觉/力修正 | MIT | **架构强相关**；先借鉴分频设计，后续再训练策略 |
| [TacDiffusion](https://github.com/popnut123/TacDiffusion) | 在六维力/力矩域生成精密装配动作 | 明确“No commercial use” | 只研究算法思想，不合入正式项目 |
| [T-Rex](https://github.com/ZhuoyangLiu2005/T-Rex) | 高频触觉反应、多速率 VLA、实机数据栈 | MIT；面向多指灵巧手，系统很重 | 长期参考，不适合作为双指夹爪第一版 |
| [facebookresearch/neuralfeels](https://github.com/facebookresearch/neuralfeels) | 视觉、触觉和本体感觉融合的物体跟踪/重建 | MIT | 适合在手位姿感知，不是夹持力控制器 |
| [HaoranLi-Data/Tactile_SoftHand_A](https://github.com/HaoranLi-Data/Tactile_SoftHand_A) | 多指触觉手 CAD、制造说明和触觉反馈演示 | 仓库未见明确许可证文件 | 只作论文/机械参考，未经授权不复制文件 |

### 8.3 仿真、数据和基准

| 项目 | 内容 | 许可证/状态 | 当前项目建议 |
| --- | --- | --- | --- |
| [facebookresearch/tacto](https://github.com/facebookresearch/tacto) | PyBullet 中渲染 DIGIT/OmniTact，含平行夹爪示例 | MIT；2024-01-01 已归档 | 可做轻量原型，但不再维护且接触形变物理精度有限 |
| [ac-93/tactile_gym](https://github.com/ac-93/tactile_gym) | TacTip/DIGIT/DigiTac 的 PyBullet RL 与 sim-to-real | GPL-3.0；Ubuntu 18.04/Python 3.8 | 借鉴任务和奖励设计；正式集成需处理 GPL |
| [purdue-mars/manifeel](https://github.com/purdue-mars/manifeel) | 视触觉策略基准，支持触觉 RGB/力场输入 | MIT；依赖特定 TacSL/Isaac Gym 包 | P3 做策略对比和消融实验 |
| [univtac/UniVTAC](https://github.com/univtac/UniVTAC) | Isaac Lab/TacEx 视触觉仿真，列出 XenseWS 模型 | 根 `LICENSE` 为 Apache-2.0，但 README 写 MIT；实机采评当前只支持 GelSight Mini | 与千觉最接近的仿真参考；先解决许可证描述冲突并等待 Xense 实机支持 |
| [gelsightinc/gsrobotics](https://github.com/gelsightinc/gsrobotics) | GelSight Mini 采集、深度、点云、标记跟踪和夹爪适配器 | GPL-3.0 | 算法和机械设计参考，不应直接复制到闭源 SDK |
| [facebookresearch/digit-interface](https://github.com/facebookresearch/digit-interface) | DIGIT UVC 设备接口 | CC BY-NC；2024-11-01 已归档 | 只用于比较设备管理方式 |

### 8.4 仿真项目选择

若目标只是尽快验证连续控制律与数据接口，先做“解析式接触模型 + 录制数据回放”，无需上完整仿真器。

若目标是触觉图像策略：

1. 轻量原型可参考 TACTO，但需接受已归档和物理精度限制；
2. 接触丰富策略可参考 TacSL/ManiFeel；TacSL 项目报告其 GPU 仿真可同时生成触觉图和接触力分布，[项目页](https://iakinola23.github.io/tacsl/)有论文和结果；
3. 希望贴近千觉形态时关注 UniVTAC，但其 README 截至调研日期仍注明真实数据采集/评估只支持 GelSight Mini，XenseWS 还在计划中；
4. 不要在没有实机校准数据时假定仿真力场与光子 SDK 力场同分布。

## 9. 数据集设计

从 P0 开始，每次实验至少记录：

| 类别 | 字段 |
| --- | --- |
| 触觉原始数据 | 左右 `Rectify`，必要时 `Difference` |
| 触觉物理量 | `Depth`、`Marker2D`、`Force`、`ForceResultant`、`TimeStamp` |
| 电机 | 角度、开口百分比、速度、反馈力矩、模式、错误码、温度 |
| 命令 | 目标位置、目标触觉力、参考速度、约束结果和安全监督状态 |
| 外部真值 | 标准测力计/六维 F/T、外部 RGB、物体位姿（有则记录） |
| 元数据 | 传感器序列号、SDK 版本、runtime 配置哈希、夹爪标定版本、物体、材质、重量、试次 ID |
| 标签 | 接触、局部滑移、整体滑移、脱落、过力、抓取成功、是否重抓 |

时间同步原则：

- 保存传感器时间戳和主机单调时钟；
- DM 反馈和命令都带主机单调时间；
- 保存原始帧序号，检测丢帧和重复帧；
- 所有派生量可从原始数据重算，避免只保存最终力值；
- 每次更换柔性层、传感器、安装角度、SDK 或标定文件都创建新配置版本。

## 10. 验证项目与验收指标

### 10.1 传感器基础

- 无接触噪声、零漂、温漂；
- 30/60/100/150 Hz 各模式的真实 FPS、丢帧率和 GPU 占用；
- 双设备同时运行的 USB 带宽、设备序列号稳定性和时间差；
- 重新插拔、进程崩溃、设备断线后的恢复行为；
- `ForceResultant` 坐标轴、符号、单位和力矩参考点。

### 10.2 力估计

- 法向力 MAE、RMSE、最大误差；
- 切向力和力矩误差；
- 不同接触位置、压头、材质和速度的泛化；
- 上升/下降迟滞；
- 10 s、60 s、10 min 保持漂移；
- 左右传感器一致性。

### 10.3 恒力闭环

- 0.5/1/2/4 N 等阶跃响应；
- 上升时间、超调、稳态误差、稳定时间；
- 软物体与硬物体上的稳定性；
- 人为扰动和负载改变后的恢复；
- 数据延迟、掉帧和断线时不继续增力。

建议按实际帧率设置延迟目标：

- 30 Hz 模式：接触到命令生效的 p95 目标小于 60 ms；
- 100–150 Hz 模式：p95 目标小于 25 ms；
- 未达到目标前，不启用高速度接触和脆弱物体自动抓取。

### 10.4 滑移恢复

物体至少覆盖光滑塑料、纸盒、金属、织物、橡胶、圆柱、薄片和可变形容器。测试静态悬挂、逐步加重、横向拉动、机械臂加减速和旋转。指标包括滑移检测提前量、误报率、漏报率、恢复成功率、最大附加力和物体损伤率。

### 10.5 安全

- 触觉软闭合限位不会被任一 API 绕过；
- 最大开口仍受当前软件限位保护；
- 触觉过力、过深、数据超时、DM 反馈超时、过温均可进入安全态；
- 高层进程崩溃后底层不会保持无限闭合力矩；
- 急停和释放路径不依赖 GPU 推理成功。

## 11. 推荐实施顺序

### P0：只采集，不闭环

- 完成双光子机械适配与线缆固定；
- 建立触觉软闭合限位；
- 固定 XenseSDK 版本，读取全部输出并核验坐标系；
- 实现双时间戳、掉帧检测、录制和离线回放；
- 采集无接触、单点压入、切向加载和双指夹持数据。

完成标准：连续运行、重插拔、数据保存和回放稳定，不向电机发送触觉控制命令。

### P1：确定性触觉闭环

- 多证据接触检测；
- 连续触觉导纳、在线刚度估计和约束预测参考调节；
- 连续接触置信度、速度/加速度约束和左右单指过力保护；
- 滑移概率连续调节目标力；
- 数据超时和过力安全回退。

完成标准：硬/软物体均能建立稳定轻抓，传感器断线不继续加力。

### P2：系统标定和产品化

- 外部 F/T 标定；
- 左右传感器一致性补偿；
- 对不同物体确定默认力、最大力和滑移恢复参数；
- 将新功能封装到 SDK，补齐 API 文档、示例和故障码；
- 加入长期稳定性、温漂、磨损和回归测试。

### P3：学习算法

- 基于 P0–P2 数据训练滑移和抓取稳定性模型；
- 评估 AnyTouch/Sparsh 类预训练表示在光子上的迁移；
- 对 ForceFlow 引入慢规划—快触觉反射；
- 仅在确定性安全控制器外层加入策略模型，模型输出受安全投影和限幅约束。

## 12. 最终技术选型

第一版建议采用：

- 两片千觉光子；
- XenseSDK 官方 `ForceResultant + Force + Marker2D + Depth + TimeStamp`；
- 双指多证据接触检测；
- 触觉法向力导纳外环；
- 切向力比值 + 标记速度 + 接触中心运动的规则式滑移检测；
- 自由空间快速闭合、接触连续减速和恒力保持的一体化连续控制律；
- Xense 与 DM 分进程，多速率控制；
- 新增触觉软闭合限位、数据超时和最大触觉力保护；
- 全量记录原始数据，为后续学习模型准备数据集。

后续优先研究：

1. Minsight 的三维力场标定与闭环实验方法；
2. Shear-based Grasp Control 的轻抓—剪切增力策略；
3. Reactive Diffusion Policy 的慢规划—快反馈结构；
4. AnyTouch/AnyTouch 2 的跨传感器表示迁移；
5. UniVTAC 的 Xense 仿真支持进展。

不建议直接并入正式 SDK 的项目：Sparsh（非商业许可）、TacDiffusion（明确禁止商业使用）、GPL-3.0 项目以及许可证不清晰的硬件仓库。可以阅读论文、独立实现算法思想，但不得直接复制受限代码。
