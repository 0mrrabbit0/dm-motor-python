# 齿轮齿条视触觉力控夹爪技术方案（审核稿）

> **路线状态（2026-08-14）：已被连续变阻尼导纳方案取代。** 本文中的接触状态机、
> R0 运行门禁、直接转矩 PI 和对象最大力参数仅保留用于历史审计。当前实现见
> [连续视触觉恒力 API](../guides/direct_tactile_force_api.md)。

> 版本：0.1-draft
> 日期：2026-08-13
> 硬件：DM 单电机 + 中心齿轮/双齿条对称平行夹爪 + 左右千觉光子触觉传感器
> 本文性质：控制算法设计输入，不代表参数已经通过实机安全验证。

## 1. 审核结论

推荐的正式路线不是“固定开口与固定力同时跟踪”，也不是用状态切换模拟柔顺，而是：

1. 自由空间采用位置轨迹，允许高速开合；
2. 默认没有物体宽度先验，从当前位置以经过验证的接触搜索速度闭合；若上层另有可靠宽度提示，才允许在提示范围外高速接近；
3. 建立双侧接触后，开口退出主目标，切换为以触觉法向力为反馈的双向力矩伺服；
4. 力伺服采用“传动前馈 + PI 反馈 + 抗饱和 + 力矩变化率限制”；
5. 滑移监督器只修改动态目标力，不直接绕过最大力和对象损伤上限；
6. 状态机只管理自由运动、接触、力控、释放和故障阶段，`FORCE_HOLD` 内始终运行连续控制律。

首选执行器是 **MIT 力矩模式**，因为齿轮齿条相对丝杠更适合双向退让。只有当实测表明 DM 力矩分辨率、齿轮静摩擦或低力极限环不满足要求时，才回退到“力 PI 输出连续速度”的实现。两条执行路径使用相同的触觉、安全和滑移上层。

## 2. 需求与可控边界

### 2.1 三个目标场景

| 场景 | 控制目标 | 首要风险 | 必要能力 |
| --- | --- | --- | --- |
| 气球充放气 | 开口随尺寸变化，平均法向力保持在目标附近 | 摩擦使夹爪不能及时向外退让 | 有符号双向力矩、低阻尼、积分消除偏差 |
| 薯片等易碎物 | 限制首次接触峰值和稳态最大力 | 触觉延迟期间已经撞坏物体 | 默认安全搜索速度、低量程力标定、硬安全层 |
| 防滑 | 使用最小稳定法向力保持物体 | 固定大力损坏物体，固定小力发生滑移 | 切向力/标记流检测、受限增力、达到上限后重抓 |

### 2.2 当前机构只有一个可控自由度

中心齿轮同时驱动两条齿条，两指等量反向平移。因此软件能控制的是两指的共同闭合量以及由它产生的平均夹持力，不能独立改变左、右指位置。

定义：

```text
F_L, F_R >= 0                    左右指面法向力幅值
F_g = (F_L + F_R) / 2            每指平均法向力，正式力控反馈
F_safe = max(F_L, F_R)           单指安全量
F_delta = (F_L - F_R) / 2        力不平衡诊断量，不是可独立控制量
```

如果 `|F_delta|` 持续过大，单电机不能通过控制律把物体重新居中；正确动作是停止增力、让机械臂调整抓取位姿或重新抓取。

## 3. 齿轮齿条运动学与力映射

### 3.1 坐标约定

当前最新标定为：

```text
theta_close = 0 rad
theta_open  = 4.452964065 rad
w_open      = 51.0 mm
```

其中 `w` 是两指内表面的总开口。为避免电机原始正负号混乱，控制器内部使用闭合正方向坐标：

```text
q = theta_open - theta_motor      # q=0 为全开，q 增大表示闭合
c = w_open - w                    # 总闭合量，单位 m
J_c(q) = dc/dq > 0                # 总闭合量对电机角的雅可比
```

仅按端点做线性估计：

```text
J_c ~= 0.051 / 4.452964065
    ~= 0.011453 m/rad
    ~= 11.453 mm/rad

dx_finger/dq = J_c / 2 ~= 5.727 mm/rad
```

对于理想中心齿轮/双齿条，若 `r_p` 是节圆半径，`N=theta_motor/theta_pinion` 是电机到齿轮的传动比，则 `J_c=2r_p/N`。工程实现仍应使用实测 `w(q)`，因为它同时覆盖内部减速比、装配误差和有效接触几何。

端点线性值只可用于首轮估算。正式标定需要至少 9 个开口点，拟合单调分段线性或单调三次曲线，并由其导数得到 `J_c(q)`。

### 3.2 虚功关系

两指各向内移动 `dc/2`。忽略损耗时：

$$
\tau_c\,dq = F_L\frac{dc}{2} + F_R\frac{dc}{2}
             = F_g J_c(q)\,dq,
$$

因此闭合正方向的理想广义力矩为：

$$
\boxed{\tau_c = J_c(q)F_g}
$$

如果 API 使用电机原始力矩方向，则：

$$
\tau_{motor}=s_c\tau_c,\qquad
s_c=\operatorname{sign}(\theta_{close}-\theta_{open}).
$$

当前标定下 `s_c=-1`，即负电机力矩为闭合方向。实现中必须从标定自动计算，不得散落硬编码负号。

按理想值估算，`0.3 N·m / 0.011453 m/rad ~= 26.2 N/指`。这远大于薯片等目标工作区间，故旧的 `0.3 N·m` 摩擦补偿或类似固定力矩不能直接用于新机构的小力控制。

### 3.3 实际传动前馈模型

齿轮摩擦、轴承摩擦、齿侧间隙、电机力矩标定和内部减速损耗使理想式不足以直接作为命令。第一版使用实测仿射模型：

$$
\boxed{\hat\tau_{ff}(q,F,d)=b_0(q,d)+b_1(q,d)F}
$$

其中：

- `d in {closing, holding, opening}` 表示运动方向/保持分支；
- `b_0` 是空载摩擦、偏置和重力等效项；
- `b_1` 是力到力矩的实测斜率，理想情况下接近 `J_c/eta`；
- `F` 使用本文定义的每指平均法向力。

`b_0,b_1` 必须通过外部低量程测力计和多开口、多力点数据辨识。静摩擦在零速附近是集合值，不能假定一个固定库仑摩擦数在开、关两个方向都成立。

## 4. 总体控制架构

```text
GraspForceRequest
        |
        v
任务阶段监督器 ------------------------------------+
  CONTACT_SEARCH -> CONTACT_BRAKE -> FORCE_CAPTURE  |
  [可选 FAST_APPROACH，有外部可靠宽度提示时启用]    |
                          |              |           |
                          +----------> FORCE_HOLD    |
                                         |           |
              LOSS_SUSPECT -> CONTACT_LOST -> REACQUIRE_SEARCH
                                         |           |
                              RELEASING / FAULT      |
                                                     v
Xense 左右同帧数据 -> 标定/配对 -> 力、接触、滑移 -> 安全投影
                                                     |
                                                     v
                             力矩前馈 + PI 力控制器
                                                     |
                                                     v
                            DM 200 Hz MIT 力矩执行层
```

触觉外环只在获得一对新的、有效的左右帧时更新。DM 200 Hz 线程在两帧之间保持或按斜率插值最新力矩命令。不能用 200 Hz 线程对同一触觉样本重复积分。

## 5. 阶段监督器

| 阶段 | 主控制量 | 进入条件 | 退出条件 |
| --- | --- | --- | --- |
| `CONTACT_SEARCH` | 受限闭合速度 | `grasp_force()` 的默认起始阶段 | 任一指接触后制动；双侧接触进入捕获 |
| `FAST_APPROACH`（可选） | 开口位置/最小加加速度轨迹 | 外部显式提供可靠宽度提示，且仍在确认的空行程 | 到提示宽度加安全余量，或任一指提前接触 |
| `CONTACT_BRAKE` | 最大安全减速度/零速 | 任一指首次可靠接触 | 双侧接触且速度足够低，或单侧过力/超时 |
| `FORCE_CAPTURE` | 力矩控制、目标力斜坡 | 双侧接触有效 | 力进入容差并稳定，或安全故障 |
| `FORCE_HOLD` | 连续力 PI | 捕获完成 | 释放命令、接触丢失、越限或故障 |
| `CONTACT_LOSS_SUSPECT` | 当帧冻结积分、快速卸载旧保持力矩 | 双侧瞬时力突降或接触置信度快速下降 | 接触恢复则无扰返回保持；丢失证据持续则确认 `CONTACT_LOST` |
| `CONTACT_LOST` | 冻结力积分、连续切换执行器 | 保持中确认接触消失 | 按请求策略进入重新搜索、停止或释放 |
| `REACQUIRE_SEARCH` | 恢复原抓取请求的安全接近策略 | `contact_loss_policy=reacquire` | 再接触后制动并重新捕获；到闭合软限位仍无接触则 `NO_CONTACT` |
| `RELEASING` | 降力后位置打开 | 用户释放 | 到目标开口 |
| `FAULT` | 由故障策略决定 | 硬过力、数据过期、位置/温度/电机故障 | 显式复位 |

这里的状态机不调节保持阶段的力。它只保证高速位置控制不会和接触后的力矩控制同时写电机，并保证切换和故障具有确定语义。

### 5.1 接触检测

每指使用法向力、深度和接触区域的迟滞判断。阈值由无接触噪声标定得到，而非写死：

$$
F_{touch,on}=\mu_{F,0}+5\sigma_{F,0},\qquad
F_{touch,off}=\mu_{F,0}+3\sigma_{F,0}<F_{touch,on}.
$$

建议的进入条件为连续 `N_on` 帧满足 `F_i >= F_touch,on`，并由 `Depth` 或接触面积提供第二证据；退出条件为连续 `N_off` 帧低于关闭阈值。最大力保护始终读取低延迟瞬时力，不等待接触置信度完成迟滞。

单侧先接触时，刚性耦合机构不能暂停某一根齿条。控制器应制动整个夹爪，然后以更低速度继续，使已接触侧推动物体或压缩软层，直到另一侧接触。若先接触侧达到 `F_single_max` 或超过超时，返回 `REGRASP_REQUIRED`，不得继续硬压。

### 5.2 接触保持、物体撤走与重新搜索

该控制器支持以下自动循环：

```text
无接触搜索
    -> 首次接触制动
    -> 双侧接触后恒力保持
    -> 物体被撤走、双侧接触消失
    -> 恢复同一次请求的无接触搜索
    -> 再次接触后重新恒力捕获
```

“无缝”表示用户不需要重新发送命令，且切换前后电机力矩、速度和目标力不会发生不受限的阶跃。
它不表示无接触阶段仍运行力 PI：没有接触时 `F_ref>0` 不存在可控的力平衡，继续积分只会
导致 windup 和闭合撞限位。

为兼顾响应速度和抗误报，接触丢失采用两级判定。

快速候选层在一个新触觉周期内检测双侧瞬时力突降：

$$
S_{loss}=\left(F_{safe}<F_{loss,fast}\right)
\lor\left(\dot F_L<-R_{loss}\land\dot F_R<-R_{loss}\right).
$$

一旦 `S_loss` 成立，当帧立刻进入 `CONTACT_LOSS_SUSPECT`：冻结力积分器、禁止增加闭合力矩，
并将旧保持力矩按专用快速卸载斜率拉向空载搜索前馈。这个快速保护不等待完整时间确认。

确认层使用每指不同的开、关阈值以及时间确认。建议的丢失证据为：

$$
L_i=(F_i<F_{touch,off})\land(A_i<A_{off})\land(D_i<D_{off}),
$$

其中 `A_i` 是接触面积，`D_i` 是压入深度。只有 `L_L and L_R` 连续满足配置的
`T_loss_confirm` 才判定物体已撤走。这样可区分：

- 力下降但深度/面积仍存在：气球放气或物体顺应，保持在 `FORCE_HOLD`，PI 主动继续闭合；
- 仅一侧丢失：进入单侧接触恢复，停止高速增力并请求调整/重抓；
- 左右力、深度和接触区都消失：进入 `CONTACT_LOST` 并执行重新搜索策略；
- 触觉帧本身过期：属于传感器故障，执行失效策略，不能当作物体撤走。

若确认窗口内力、深度或接触面积恢复，则将上一力矩作为初值，按第 6.5 节无扰返回
`FORCE_HOLD`；因此一次噪声尖峰不会造成夹爪突然重新闭合。

确认接触丢失的周期执行：

1. 清除已冻结的力积分器，防止旧目标力留下闭合偏置；
2. 保存当前 `q,dq,tau_cmd`，从当前速度生成新的 S 曲线速度参考；
3. 首个重新搜索周期令新执行器输出等于上一周期力矩，随后按 `r_tau` 和加加速度限制过渡；
4. 恢复该次请求原有的 `approach_speed` 和对象安全配置，而不是不受限的电机最高速度；
5. 任一指重新接触时立即进入 `CONTACT_BRAKE`，再按第 6.5 节重新初始化力积分器并捕获目标力；
6. 到标定的闭合软限位仍无接触时停止搜索并返回 `NO_CONTACT`，不得顶住机械端点继续积分。

若重新搜索使用力矩层速度伺服，可通过以下初始化实现无扰切换：

$$
\tau_v=b_0(q,closing)+K_{Pv}(v_{ref}-v)+K_{Iv}z_v,
$$

$$
v_{ref,0}=v_{current},\qquad
z_{v,0}=\frac{\tau_{previous}-b_0(q,closing)-K_{Pv}(v_{ref,0}-v)}{K_{Iv}}.
$$

随后将 `v_ref` 按加速度和加加速度限制斜坡到原 `approach_speed`。快速卸载的响应下限
由触觉帧周期、推理延迟和双路配对决定；开始重新搜索还需要
`T_loss_confirm`。两者都应实测 p99，不能宣称数学意义上的零延迟。

### 5.3 安全接触速度

定义：

- `v_c`：总闭合速度，m/s；
- `a_b`：可验证的总闭合减速度，m/s²；
- `T_d`：从物理接触到制动力矩生效的 p99 端到端延迟；
- `k_u=dF_safe/dc`：以总闭合量为自变量的接触刚度上界，N/m；
- `F_peak,max`：对象允许的首次接触峰值。

延迟和制动引起的额外总闭合距离近似为：

$$
d_{extra}=v_cT_d+\frac{v_c^2}{2a_b}.
$$

要求：

$$
F_{touch}+k_ud_{extra}\le F_{peak,max}.
$$

令 `d_allow=(F_peak,max-F_touch)/k_u`，得到可直接计算的速度上界：

$$
\boxed{v_{contact,max}=a_b\left(\sqrt{T_d^2+\frac{2d_{allow}}{a_b}}-T_d\right)}.
$$

这解释了为什么测得的空载全行程速度不能直接作为薯片接触速度。默认没有宽度先验，
所以 `grasp_force()` 从当前位置全程使用这个安全搜索速度。不同对象配置可以有不同的
已验证搜索速度；未知对象使用全局保守默认值。

这是传感可观测性的物理限制：光子触觉只有发生物理接触后才产生接触信号。没有外部视觉、
测距或可靠历史宽度时，任何算法都无法在碰撞前知道物体位于 40 mm 还是 5 mm。可选的
`FAST_APPROACH` 是上层提供额外信息后的优化，不是基础抓取接口的前提。

## 6. 接触后的正式控制律

### 6.1 传感器处理

控制反馈使用低延迟一阶滤波，安全反馈使用瞬时值或截止频率更高的轻滤波值：

$$
\alpha_k=1-e^{-\Delta t_k/T_F},\qquad
\bar F_g[k]=\bar F_g[k-1]+\alpha_k(F_g[k]-\bar F_g[k-1]).
$$

必须用帧时间戳计算真实 `Delta t_k`。配对时间差、帧年龄或数据质量不满足配置时，不更新积分器，也不允许继续增加闭合力矩。

### 6.2 动态目标力

基础目标使用变化率限制，避免接触瞬间施加力阶跃：

$$
F_{base}[k]=\operatorname{move\_towards}
  (F_{base}[k-1],F_{request},r_F\Delta t_k).
$$

滑移支路产生非负增量 `Delta F_slip`，最终目标为：

$$
F_{ref}[k]=\min(F_{base}[k]+\Delta F_{slip}[k],F_{object,max}).
$$

### 6.3 力矩前馈 + PI

误差定义为：

$$
e_F[k]=F_{ref}[k]-\bar F_g[k].
$$

未限幅的闭合正方向力矩为：

$$
\boxed{\tau_u[k]=\hat\tau_{ff}(q[k],F_{ref}[k],d)
      +K_P e_F[k]+K_I z[k]}
$$

其中积分状态：

$$
z^+[k]=\operatorname{clip}(z[k]+e_F[k]\Delta t_k,z_{min},z_{max}).
$$

第一版不使用力微分项。视触觉的帧率、推理延迟和噪声会使 `dF/dt` 放大噪声；上升力过快应由安全预测器减力，而不是把未经验证的 D 项并入主环。

### 6.4 限幅、变化率与抗饱和

先应用有符号力矩上下限，再应用力矩变化率限制：

$$
\tau_s[k]=\operatorname{clip}(\tau_u[k],-\tau_{open,max},\tau_{close,max}),
$$

$$
\tau_{cmd}[k]=\operatorname{clip}
  (\tau_s[k],\tau_{cmd}[k-1]-r_\tau\Delta t_k,
               \tau_{cmd}[k-1]+r_\tau\Delta t_k).
$$

采用条件积分抗饱和：如果输出未饱和，或当前误差会把输出从饱和方向拉回，则接受 `z+`；否则保持原积分状态。

```text
if output_is_not_saturated:
    z = z_plus
elif tau_cmd >= upper_limit and e_F < 0:
    z = z_plus
elif tau_cmd <= lower_limit and e_F > 0:
    z = z_plus
else:
    z unchanged
```

转换为 DM 原始命令：

$$
\tau_{DM}=s_c\tau_{cmd}.
$$

MIT 内层仅保留保证稳定所需的最小 `kd_force`，`kp=0`。过大的电机速度阻尼会抵抗气球把夹爪向外推开，并形成额外夹持力，因此 `kd_force` 也必须通过外力退让试验辨识，不能沿用位置模式的 `kd`。

### 6.5 无扰切换

进入 `FORCE_CAPTURE` 时，不把积分器清零后直接施加新力矩。令上一阶段实际闭合力矩为 `tau_prev`，则：

$$
z_0=\operatorname{clip}\left(
\frac{\tau_{prev}-\hat\tau_{ff}(q,F_{ref,0},holding)-K_Pe_{F,0}}{K_I},
z_{min},z_{max}\right).
$$

`F_ref,0` 从当前力或触碰力开始，再斜坡到用户目标。这样位置/制动控制与力控制交接时，力矩命令连续。

### 6.6 为什么它能实现气球恒力

- 充气时 `F_g > F_ref`，`e_F < 0`，PI 降低闭合力矩；偏差足够大时命令变为开方向力矩，开口主动增大；
- 放气时 `F_g < F_ref`，`e_F > 0`，闭合力矩增加，开口主动减小；
- 没有固定开口或虚拟回位弹簧，因此尺寸变化结束后，夹爪停在新的力平衡开口；
- 如果静摩擦使小偏差无法运动，积分器会逐步跨过 breakaway 力矩，但仍受过力保护和力矩斜率约束。

### 6.7 力矩模式不合格时的回退控制律

若 R0 试验发现小力力矩命令不可重复，回退为力 PI 输出总闭合速度：

$$
v_c^*[k]=\operatorname{clip}
  (K_{Pv}e_F[k]+K_{Iv}z_v[k],-v_{open,max},v_{close,max}),
$$

$$
q^*[k+1]=\operatorname{clip}
  (q[k]+v_c^*[k]\Delta t_k/J_c(q[k]),q_{open},q_{close}).
$$

该分支仍不含固定开口目标。在线 `dF/dc` 只能用于预测一步位移和阻止会恶化误差的离散命令，参考自适应触觉力控项目；它不是正式主环的必要条件。

## 7. 独立安全控制层

安全层在 PI 之后投影最终命令，优先级高于滑移和目标力。

### 7.1 力与压入安全

```text
if F_safe >= F_global_hard or penetration >= penetration_hard:
    command bounded opening torque
    enter FAULT

elif F_safe >= F_object_max:
    forbid additional closing torque
    apply proportional bounded relief
    if violation persists: REGRASP_REQUIRED or FAULT
```

软过力退让可写为：

$$
\tau_{safe}=\min\left(
\tau_{cmd},-K_R(F_{safe}-F_{object,max})_+
\right).
$$

闭合正方向下，该投影在刚到对象上限时禁止继续闭合，超过上限后给出受限开方向力矩。
硬限制必须使用 `F_safe=max(F_L,F_R)`，不能使用平均力掩盖单指过力。

### 7.2 行程与方向安全

闭合坐标范围为 `q in [q_open,q_close]`：

- 接近全开端时禁止负的开方向力矩；
- 接近全闭端时禁止正的闭方向力矩；
- 位置越界、速度越界和标定缺失时禁止启动力控；
- `w(q)` 和力矩符号必须来自同一份带版本标识的标定文件。

### 7.3 数据失效

发生触觉过期、左右帧失配、序列号变化或推理异常后：

1. 立即冻结积分器并禁止增加闭合力矩；
2. 短暂降级只能使用已验证的电机力矩保持值；
3. 超过 grace period 后按任务策略受控释放或进入阻尼保持；
4. 易碎物台架测试默认 `fail_release`；高处搬运可能选择 `fail_hold_then_release`，但必须由调用方显式声明。

任何策略都不能在触觉丢失后继续积分闭合。

## 8. 滑移检测与目标力调节

### 8.1 第一版输入特征

对每个传感器独立计算：

1. 摩擦利用率：

$$
\rho_i=\frac{\sqrt{F_{t1,i}^2+F_{t2,i}^2}}{F_{n,i}+\epsilon}.
$$

2. 标记点平均切向速度。设 `D_j(t)` 是稳定接触参考帧到当前帧的 Marker2D 位移：

$$
v_j(t)=\frac{D_j(t)-D_j(t-\Delta t)}{\Delta t},\qquad
\bar v_x=\frac1n\sum_jv_{x,j},\quad
\bar v_y=\frac1n\sum_jv_{y,j}.
$$

3. 标记位移幅值直方图的 Shannon 熵。令 `r_j=||D_j||`，按论文方法分为 `B=15` 个桶：

$$
H=-\sum_{b=1}^{B}p_b\log(p_b+\epsilon),\qquad
\dot H\approx\frac{H[k]-H[k-1]}{\Delta t_k}.
$$

4. 接触中心速度、接触面积变化和 Xense `Force` 力场的空间不均匀度，作为补充诊断。

Xense 应在一次 `selectSensorInfo` 调用中取得 `ForceResultant`、`Force`、`Depth`、`Marker2D`/`Mesh3DFlow` 和 `TimeStamp`，保证同一传感器内为同帧数据。

### 8.2 可解释检测器

在没有本机标注数据前，不伪造一个“通用模型”。第一版用经过稳定/滑移实验确定的迟滞区间构造 `smoothstep` 分数：

```text
s_rho = smoothstep(rho_warn, rho_slip, rho)
s_v   = smoothstep(v_warn,   v_slip,   marker_speed)
s_H   = smoothstep(h_warn,   h_slip,   positive_entropy_rate)

p_finger = max(s_rho, min(s_v, s_H))
p_slip   = max(p_left, p_right)
```

含义是：接近实测摩擦边界可单独触发；否则必须同时看到标记相对运动和位移场无序度增加。检测器只在双侧接触稳定、目标力斜坡结束后启用；主动开合后的 blanking window 内不判滑移。

论文中的熵和熵变化率随物体而变，后续应使用本机标注数据训练 LogReg/SVM/轻量时序模型。模型输出仍必须经过迟滞和连续帧确认。

FORTE 在 2 kHz 模拟传感器上使用 Welch PSD 和 10–50 Hz 频带。这个具体频带不能复制到光学触觉：若 Xense 实际采样率为 `f_s`，任何 PSD 上限都必须小于 Nyquist 频率，并由本机滑移谱数据选择。第一版不把 PSD 作为安全关键特征。

### 8.3 滑移增力控制律

$$
\dot{\Delta F}_{slip}=
K_{up}p_{slip}
-K_{down}c_{stable}(1-p_{slip}),
$$

$$
\Delta F_{slip}\in[0,F_{object,max}-F_{base}],\qquad K_{up}>K_{down}.
$$

这样检测到滑移时快速增力，稳定一段时间后慢速减力，逐渐搜索最小稳定夹持力。若达到 `F_object,max` 后仍持续滑移，返回 `GRASP_INFEASIBLE` 或 `REGRASP_REQUIRED`，不得突破对象损伤上限。

对于竖直静态夹持，若已知物体重量 `mg` 和最小摩擦系数 `mu_min`，可给出每指基础力下界：

$$
F_{base}\ge\frac{mg}{2\mu_{min}}.
$$

未知重量或摩擦系数时，以低基础力起步并由滑移支路增加，但这不替代对脆性对象最大允许力的测量。

## 9. 参数辨识与整定步骤

### R0-A：几何和符号

1. 在 0%–100% 之间至少记录 9 个电机角和总开口测量点；
2. 拟合单调 `w(q)` 并计算 `J_c(q)`；
3. 自动验证闭合力矩符号、开口/闭口软限位和左右传感器法向轴；
4. 将标定版本、硬件序列号和时间写入唯一标定文件。

当前仓库根标定与 SDK 内置标定的 `angle_open` 不一致，实施前必须确定唯一来源并重新生成交付包，避免控制器和 SDK 使用不同雅可比。

### R0-B：传动和小力能力

1. 空载慢速开、关扫描，记录 `q,dq,tau`，得到方向相关 `b_0(q,d)`；
2. 在多个开口和 `0.05–2 N` 工作区间，用外部低量程测力计施加/保持已知力；
3. 拟合 `tau=b_0+b_1F`，记录残差、迟滞和温漂；
4. 测量最小可重复正/负力矩、breakaway 力矩和反向间隙；
5. 用外力推开已夹持的弹性工装，分别扫描 `kd_force`，选择不振荡前提下最小值。

门禁：如果目标力小于 `max(5 sigma_force, 3 delta_force_repeatable)`，或最小力矩步进折算的力大于对象容许调节分辨率，则不得进入薯片实验，应改执行策略或增加机械柔顺/力矩分辨率。

### R0-C：力环模型与 PI

在泡棉/弹簧工装上对小力矩做安全阶跃，拟合局部模型：

$$
G(s)=\frac{F(s)}{\tau(s)}
\approx\frac{K}{Ts+1}e^{-Ls}.
$$

以 IMC 形式给出 PI 初值：

$$
K_P=\frac{T}{K(\lambda+L)},\qquad
K_I=\frac{1}{K(\lambda+L)}.
$$

初次测试取保守 `lambda >= max(T,3L,4T_sample)`，随后以力峰值、恢复时间和噪声为依据逐步减小。每类明显不同刚度的对象都要验证；在线刚度估计可用于接触速度和增益调度，但不得在没有边界时任意放大增益。

### R0-D：延迟和接触速度

测量从传感器发生接触到 DM 力矩实际变化的 p50/p95/p99，包括曝光、Xense 推理、双帧配对、Python 调度、USB/CAN 和电机响应。用标准弹簧/不同硬度工装辨识 `k_u`，再用第 5.3 节公式生成每个对象配置的 `contact_speed`。

### R0-E：滑移数据

采集稳定、初始滑移、整体滑移和接触丢失数据，覆盖不同材质、重量、方向和目标力。阈值只从训练集确定，在未见物体上报告误报率、漏报率、检测延迟和发生滑移后的位移。

## 10. 每个触觉周期的可执行伪代码

```python
pair = get_new_paired_tactile_frame()
dt = pair.timestamp - last_pair.timestamp
validate_age_sync_quality(pair)

left = estimate_contact_force_slip(pair.left)
right = estimate_contact_force_slip(pair.right)

F_g = 0.5 * (left.normal_n + right.normal_n)
F_safe = max(left.instant_normal_n, right.instant_normal_n)

if hard_limit_violated(F_safe, left, right, motor):
    publish_bounded_opening_torque()
    enter_fault()
    return

state = phase_supervisor.step(left, right, motor, request)

if state == CONTACT_LOSS_SUSPECT:
    force_integral.freeze()
    publish_fast_unload_torque(previous_tau_cmd)
    return

if state == CONTACT_LOST:
    force_integral.reset()
    if request.contact_loss_policy == "reacquire":
        reacquire_controller.initialize_bumpless(motor, previous_tau_cmd)
    return

if state in (FAST_APPROACH, CONTACT_SEARCH, REACQUIRE_SEARCH, CONTACT_BRAKE):
    publish_motion_reference(state)
    return

if state in (FORCE_CAPTURE, FORCE_HOLD):
    p_slip = slip_detector.step(left, right, dt)
    F_ref = force_reference.step(request.target_force_n, p_slip, dt)
    F_bar = force_filter.step(F_g, dt)
    error = F_ref - F_bar

    tau_ff = transmission_map(q, F_ref, direction="holding")
    tau_u = tau_ff + kp_force * error + ki_force * integral
    tau_cmd = project_force_position_torque_limits(tau_u, F_safe, q)
    tau_cmd = slew_limit(tau_cmd, previous_tau_cmd, dt)
    integral = conditional_anti_windup(integral, error, tau_u, tau_cmd, dt)

    publish_dm_torque(sign_close * tau_cmd, kd=kd_force)
```

DM 200 Hz 线程必须额外检查触觉参考年龄。参考过期时立即禁止继续闭合，并执行配置的失效策略。

## 11. 正式 SDK 接口建议

```python
result = gripper.grasp_force(
    target_force_n=0.8,                 # 每指平均法向力目标
    max_force_n=1.2,                    # 任一单指对象上限
    approach_speed_mm_s=2.0,            # 可选；不填时使用对象配置/安全默认值
    slip_control=True,
    contact_loss_policy="reacquire",   # 物体撤走后恢复原安全搜索策略
    timeout_s=5.0,
    tactile_failure_policy="release",
)
```

普通调用不提供物体宽度，也不提供最小开口：

- `approach_speed_mm_s` 是整个未知接触区的最高闭合速度；不填时由对象配置选择，最终仍受经过实机验证的全局上限约束；
- 机械最小开口来自夹爪标定/安全配置，始终在底层生效，不允许普通调用覆盖；
- 到达最小开口仍未接触时返回 `NO_CONTACT`；保持期间到达该边界仍欠力时返回 `FORCE_UNREACHABLE`；
- 开口是状态量和安全约束，不是 `FORCE_HOLD` 的跟踪目标；
- `contact_loss_policy="reacquire"` 表示同一命令内自动重新搜索；还应支持 `stop` 和 `release`，避免所有应用都在用户取走物体后自动闭合；
- 重新搜索恢复该请求的 `approach_speed_mm_s`，不会绕过对象速度配置或全局安全上限。

上层视觉、测距或历史抓取偶尔能提供可靠宽度时，通过独立的高级选项启用高速空行程：

```python
result = gripper.grasp_force(
    target_force_n=0.8,
    max_force_n=1.2,
    approach_hint=FastApproachHint(
        expected_width_mm=20.0,
        uncertainty_mm=3.0,
        fast_speed_mm_s=75.0,
    ),
)
```

`approach_hint` 缺省为 `None`，不属于完成力控抓取的必要参数。只有提示的误差边界经过验证，
且切换点保留制动距离时才允许启用。

状态返回至少包含：

```text
lifecycle, contact_cycle, actual_opening_mm, target_force_n, dynamic_force_n,
left_force_n, right_force_n, force_error_n, torque_command_nm,
slip_probability, contact_left, contact_right,
tactile_age_ms, pair_delta_ms, active_limit, fault_reason,
calibration_version
```

## 12. 验证顺序与验收门禁

1. **空载和限位**：验证新机构的角度/开口/力矩符号以及两端投影；
2. **标准测力计**：验证 Xense 法向力、力矩前馈和小力重复性；
3. **弹簧工装**：整定力 PI，做力阶跃和手动向内/向外扰动；
4. **接触循环**：反复执行接触、恒力、快速撤走、重新接触，测量切换延迟和命令连续性；
5. **气囊/泡棉**：验证外界尺寸变化时双向移动且无固定开口回位；
6. **硬物接触**：验证接触速度公式和 p99 峰值；
7. **纸杯/薄饼干**：逐步逼近易碎对象，不直接从硬块跳到薯片；
8. **滑移台架**：先只检测不增力，再开启受限增力；
9. **真实气球、薯片和搬运**：统计成功、损坏、峰值、掉落和故障原因。

建议首轮判据采用相对物理能力的门禁，而不是凭空指定漂亮数值：

```text
hold_RMSE <= max(10% * target_force, 3 * sensor_noise_sigma)
F_safe_peak <= object_peak_limit
steady F_safe <= object_max_force
no closing command after tactile watchdog expiry
no command beyond calibrated opening/closing limit
bounded torque/velocity across HOLD -> LOSS_SUSPECT -> CONTACT_LOST -> REACQUIRE
slip at max object force -> regrasp, never force escalation
```

所有图表同时记录电机角度/速度/反馈力矩、左右瞬时/滤波触觉力、目标力、PI 各项、最终力矩、触觉时间戳、活动限幅和状态，才能定位是传感器、调度、传动还是控制器问题。

## 13. 论文与开源方法的采用决策

| 来源 | 原方法 | 本项目决策 |
| --- | --- | --- |
| [Bio-Inspired 2-DoF Gripper](https://arxiv.org/abs/2311.07257) | 自由位置阶段、接触建立、保持阶段；内部力 PI；独立手指补偿外力 | 采用分阶段和 PI 思路；不采用独立左右指控制，因为当前只有 1 DoF |
| [Minsight](https://arxiv.org/abs/2304.10990) | 触觉力前馈 + PI，经机器人雅可比转置映射到关节力矩 | 采用；把多关节 `J^T` 化为齿轮齿条标量 `J_c`，并加入实测传动前馈 |
| [Adaptive Tactile Force Control](https://github.com/hsp-iit/adaptive-tactile-force-control) | 在线估计位置—力多项式斜率，按执行器最小位置 tick 预测下一步 | 作为低分辨率位置回退方案；力矩主方案不照搬离散 tick 控制 |
| [Shear-based Grasp Control](https://arxiv.org/abs/2503.17501) | 用剪切力变化率作为 PID 误差，调节法向抓取 | 采用“剪切变化预示负载变化”的监督思想；不复制其 SoftHand 增益和五指几何 |
| [Force-field Entropy Slip](https://arxiv.org/abs/2303.00935) | Marker 速度、15 桶 Shannon 熵和熵变化率，经分类器判断滑移 | 采用公式并用本机数据重新定阈值/训练；不宣称论文阈值可跨传感器使用 |
| [FORTE](https://github.com/merge-lab/FORTE) | 2 kHz 力数据、Welch PSD、10–50 Hz 滑移检测、脆弱物抓取 | 采用实时缓冲与实验方法；不复制 2 kHz 频带到光学传感器 |
| [TF-Gripper / RETAF](https://arxiv.org/abs/2602.10013) | 高频直接力调节与较慢上层策略解耦，面向力敏操作 | 采用分层架构依据；截至审核时方法代码未完整发布，不作为可复制实现 |
| [XenseSDK selectSensorInfo](https://xensesdk-cn.readthedocs.io/zh-cn/latest/XenseSDK/usr/API/selectSensorInfo.html) | 同次调用返回 ForceResultant、Force、Depth、Marker2D、Mesh3DFlow、TimeStamp | 直接采用同帧采集约束 |

## 14. 审核时需要确认的决策

1. 目标力统一定义为“每指平均法向力”，而不是左右两指力之和；
2. 正式执行路径首选 MIT 力矩，R0 不通过才回退连续速度；
3. 主 API 不要求预计开口；可靠宽度提示仅作为可选的高速接近优化，不参与保持阶段；
4. 单自由度无法控制左右力平衡，不平衡只能触发重抓；
5. 薯片安全必须依赖实测低量程力能力、延迟和接触刚度；
6. 滑移只允许把目标力增加到对象上限，到上限仍滑移则失败/重抓；
7. 旧丝杠 LuGre、丝杠自锁和固定 `0.3 N·m` 摩擦补偿假设全部退出新机构正式模型。
8. 物体撤走属于正常接触事件，不是传感器故障；可按请求自动恢复安全搜索，但单侧丢失不得直接高速闭合。

上述八点确认后，实施顺序应为 R0 几何/力矩辨识，再实现力矩 PI MVP；不应先在现有完整导纳类上继续叠加状态和参数。

## 15. 实施状态（2026-08-13）

软件 MVP 已按本文方案实现：

- 新增独立 `DirectForceController`，旧完整导纳控制器仅作为兼容/实验接口保留；
- 正式 `grasp_force()` 不接收物体宽度或目标开口，支持接触丢失后的自动重捕获；
- DM 200 Hz 层新增闭合正坐标的直接触觉转矩参考、双端限位和参考超时看门狗；
- 已实现目标力斜坡、前馈 + PI、无扰积分初始化、抗饱和、有符号转矩/斜率限制、单指过力退让；
- 已实现单侧接触保护、双侧接触丢失确认、`stop/release/reacquire` 策略和故障失效策略；
- Xense 同帧采集已包含 `ForceResultant + Force + Depth + Marker2D + TimeStamp`，滑移基线融合摩擦利用率与标记运动/熵；
- 根标定与 SDK 内置标定已统一为 `angle_open=4.452964065003432 rad`；
- 自动化测试覆盖控制阶段、双向转矩、撤物重捕获、单侧失联、双端限位、过力和看门狗。

尚未完成且不允许由软件猜测的是 R0 实机辨识：方向相关传动前馈、低力可重复性、
`kd_force`、力 PI、端到端 p99 延迟和对象安全接触速度。配置默认
`direct_force.verified=false`；只有这些参数经台架审核后才允许使能直驱力控。
