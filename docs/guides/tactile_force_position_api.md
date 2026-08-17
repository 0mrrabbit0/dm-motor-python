# 触觉力位融合 API

> **状态（2026-08-13）：兼容保留的实验 API。** 正式接口已实现为接触后不追踪固定开口的
> [`grasp_force(...)`](./direct_tactile_force_api.md)。本页只描述旧接口，避免两种语义混淆。

## 运行前提

该接口同时控制夹爪位置和左右千觉光子触觉传感器反馈。它不是“给定力后无限闭合”的
纯力控：`target_opening_pct` 是本次抓取允许到达的最小开口，`target_force_n` 是接触后
连续跟踪的目标夹持力。先满足稳定力时保持力；先到位置且没有建立双侧接触时返回
`no_contact`，不会越过位置边界继续寻找物体。

控制接口只接受 `validated: true` 的传感器配置，而且运行时序列号必须逐一匹配。仓库的
`configs/examples/tactile_control.example.json` 故意设为未验证，不能直接驱动电机。先运行
独立的触觉自标定工具：

```bash
python3 examples/09_tactile_force_calibration.py \
  --left OG001764 \
  --right OG001765 \
  --output tactile_control.json
```

该工具只连接千觉传感器，绝不连接或驱动 DM 电机。它在双侧无接触时调用 XenseSDK
`calibrateSensor()`，采集零偏，并使用 OG 传感器局部 Z 法向及每个序列号随千觉运行配置
提供的 `ForceResultant` 标定。正常自标定无需手压或砝码。

需要额外检查安装方向和传感器响应时，可加 `--response-test`，按提示分别轻压左右指面。

如果项目需要可溯源的绝对力精度，可选用测力计或标准载荷做单点复核。参数单位是牛顿：

```bash
python3 examples/09_tactile_force_calibration.py \
  --left OG001764 --right OG001765 \
  --known-force 4.0 --max-force 4.0 \
  --output tactile_control.json --overwrite
```

`4.0 N` 约等于 `408 gf`；不要把 `4000 g` 写成 `--known-force 4000`。若确实使用
`4000 gf`，对应约 `39.2 N`，且必须先确认传感器、夹具和夹爪硬件量程。

## 快速开始

```python
from dm_gripper import Gripper

with Gripper() as gripper:
    gripper.connect_tactile(
        "LEFT_SERIAL",
        "RIGHT_SERIAL",
        config_path="tactile_control.json",
    )
    result = gripper.grasp_tactile(
        target_opening_pct=20.0,
        target_force_n=2.0,
        max_force_n=4.0,
        max_close_speed_pct_s=20.0,
        timeout_s=5.0,
        adaptive_slip=True,
    )
    if result.success:
        gripper.set_grasp_force(2.5, max_force_n=4.0)
        state = gripper.get_tactile_state()
        print(state.control_force_n, state.actual_opening_pct)
        gripper.release_tactile(open_to_pct=100.0)
```

完整命令行示例：

```bash
python3 examples/08_tactile_force_position_grasp.py \
  --left LEFT_SERIAL --right RIGHT_SERIAL \
  --config tactile_control.json
```

抓取示例会先检查配置文件、`validated` 状态及左右序列号，再创建 `Gripper`。因此路径
错误或配置无效不会打开 DM-FDCAN，也不会使能电机。

## `connect_tactile`

```python
gripper.connect_tactile(left_serial, right_serial, *, config_path)
```

打开两片传感器、启动两路独立采集线程，并使用有界缓冲区做主机单调时间最近邻配对。
只有第一对合法帧到达后才返回。配置未验证、序列号不匹配、缺少 XenseSDK、设备打开
失败或 3 秒内没有合法数据时抛出异常，绝不退化成普通夹爪闭合。

## `grasp_tactile`

```python
result = gripper.grasp_tactile(
    target_opening_pct,
    target_force_n,
    max_force_n,
    max_close_speed_pct_s=20.0,
    timeout_s=5.0,
    adaptive_slip=True,
)
```

参数：

| 参数 | 单位 | 约束 | 含义 |
| --- | --- | --- | --- |
| `target_opening_pct` | % | `[minimum_opening_pct, 当前开口]` | 本次抓取最小允许开口，0 为闭合、100 为全开 |
| `target_force_n` | N | `> 0` | 双侧接触建立后的目标夹持力 |
| `max_force_n` | N | `> target_force_n` 且不高于配置验证值 | 任一指面和自适应目标均不得越过的硬上限 |
| `max_close_speed_pct_s` | %/s | `> 0` 且不高于配置验证值 | 自由空间闭合速度上限 |
| `timeout_s` | s | `> 0` | 从命令开始到结果完成的最长时间 |
| `adaptive_slip` | bool | — | 根据连续滑移概率限速增加目标力 |

返回不可变 `TactileGraspResult`。`success=True` 只表示双侧接触力在容差内稳定保持了配置
指定的持续时间；成功返回后后台控制器仍保持活动。常见 `reason` 为
`target_force_reached`、`no_contact`、`position_limit_reached`、`timeout`、`cancelled`
和 `fault`。

用户请求速度还必须低于配置中的 `verified_max_close_speed_pct_s`。默认是保守的
`20%/s`；只有完成最坏触觉延迟、硬物体刚度和峰值力实机测试后才能提高这个配置值。
同理，`max_force_n` 不得高于 `verified_max_force_n`，默认上限为 4 N。

## 保持、释放和停止

```python
gripper.set_grasp_force(target_force_n, max_force_n=None)
state = gripper.get_tactile_state()
gripper.release_tactile(open_to_pct=100.0, max_open_speed_pct_s=60.0)
gripper.stop_tactile()
gripper.disconnect_tactile()
```

- `set_grasp_force` 只对活动抓取生效，目标力连续变化，不重启抓取过程。
- `get_tactile_state` 返回生命周期、位置、左右力、控制力、接触置信度、滑移概率、
  在线刚度、数据年龄、同步差和约束状态。完整导纳诊断还包括
  `elastic_displacement_pct`、`elastic_velocity_pct_s` 和
  `force_integral_velocity_pct_s`。
- `release_tactile` 先按斜率降低力参考并微退，接触力降到阈值后再打开到指定位置。
- `stop_tactile` 取消抓取并在当前位置阻尼保持。
- `disconnect_tactile` 停止服务并释放两片 Xense 设备。
- 调用原有 `set_position`、`set_torque` 或 `stop` 会先安全取消当前触觉控制，避免两套
  控制器同时写电机。

## 控制与安全语义

正常闭合没有 `FAST_APPROACH/CONTACT_APPROACH/FORCE_HOLD` 速度状态切换。每个新触觉帧
运行一次质量—阻尼—弹簧完整导纳、慢速力积分、接触刚度估计和标量约束优化；DM 200 Hz 层使用 MIT
`q+dq+低刚度 kp/kd` 执行最新参考。触觉参考过期后，电机层自动转为当前位置阻尼保持。

完整导纳参数位于配置文件的 `controller` 节点：

| 参数 | 含义 | 调大后的主要效果 |
| --- | --- | --- |
| `admittance_mass` | 快速支路虚拟质量 | 响应更慢、更平滑 |
| `admittance_damping` | 快速支路虚拟阻尼 | 退让更慢、振荡更小 |
| `admittance_stiffness_n_per_pct` | 虚拟弹簧刚度 | 同样外力下退让距离更小 |
| `admittance_max_displacement_pct` | 弹性支路最大位移 | 允许更大的瞬时柔顺行程 |
| `force_integral_gain_pct_s_per_n` | 慢速平衡点增益 | 稳态力误差消除更快 |
| `force_integral_max_speed_pct_s` | 慢速支路限速 | 平衡点最大移动速度更高 |

工程配置的起始值为 `M=0.005`、`D=0.07`、`K=0.25 N/%`。因此忽略动态和限幅时，
额外 `1 N` 外力约对应 `4%` 行程（51 mm 行程约为 2.04 mm）的弹性退让。若需要更软的
手感，优先降低 `admittance_stiffness_n_per_pct`；若需要更快的初始退让，降低质量或阻尼，
但必须重新检查振荡和最大力峰值。

安全约束包括最小开口、已验证最高闭合速度、正常加速度、安全减速度、左右单指最大
力、最大压入深度、触觉数据年龄、双路同步差和电机反馈故障。详细算法见
[`continuous_tactile_force_position_control.md`](../architecture/continuous_tactile_force_position_control.md)。
