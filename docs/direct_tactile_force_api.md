# 连续视触觉恒力 API

该接口面向单电机中心齿轮—双齿条平行夹爪。它不需要物体宽度、目标开口、接触状态机
或每次调用时指定最大力。自由运动、首次接触、恒力保持、物体形变和物体撤走始终执行
同一条连续变阻尼导纳控制律。

## 控制律

```text
F = (F_left + F_right) / 2
M * dv/dt + D(F, dF/dt) * v = Kf * (F_target - F)
dx_reference/dt = v
```

`v > 0` 表示闭合。`D` 随接触力和正向力变化率连续增大，因此自由空间快速闭合，接触
时自动增加阻尼；力高于目标时 `v` 自然变为负值。物体撤走后 `F` 回到零，下一触觉帧
直接恢复闭合，不存在接触丢失确认或重新搜索阶段。

夹爪位置只作为导纳积分状态和标定机械边界，不是物体宽度目标。内层由达妙 MIT
位置—速度环跟踪参考，并使用固定设备力矩限幅。

## 快速开始

```python
from dm_gripper import Gripper

with Gripper() as gripper:
    gripper.connect_tactile(
        "OG001765",
        "OG001764",
        config_path="tactile_control.json",
    )
    result = gripper.grasp_force(
        target_force_n=0.3,
        timeout_s=15.0,
        slip_control=False,
    )
    if not result.success:
        raise RuntimeError(result.reason)

    # 成功返回后，后台仍持续执行同一条导纳控制律。
    gripper.set_grasp_force(0.4)
    state = gripper.get_force_state()
    print(state.control_force_n, state.close_speed_pct_s)

    gripper.release_force(open_to_pct=100.0)
```

完整实机示例见 `examples/10_direct_tactile_force_grasp.py`。

## `grasp_force`

```python
gripper.grasp_force(
    target_force_n,
    *,
    slip_control=False,
    tactile_failure_policy="release",
    timeout_s=15.0,
)
```

| 参数 | 单位 | 含义 |
| --- | --- | --- |
| `target_force_n` | N/指 | 左右触觉法向力的平均目标，必须大于 0 |
| `slip_control` | bool | 根据滑移概率连续提高内部目标；默认关闭 |
| `tactile_failure_policy` | — | 触觉采集或推理故障时选择 `release` 或 `hold` |
| `timeout_s` | s | 等待首次稳定达到目标力的期限；成功后的后台控制不受影响 |

接口没有 `max_force_n`。力暂时高于目标时，导纳方程直接生成开向速度，不会返回
`overforce`、`regrasp_required` 或因左右力不均停止。

## 返回值和运行状态

`ForceGraspResult` 包含首次达到目标时的目标力、平均力、左右力、开口和耗时。
`contact_cycle` 只统计达到稳定目标力的次数，不参与控制。

```python
state = gripper.get_force_state()
```

关键状态字段：

- `direct_force_phase`：活动时固定为 `continuous_admittance`；
- `target_force_n`、`adaptive_force_n`、`control_force_n`；
- `left_force_n`、`right_force_n` 和左右接触诊断；
- `close_speed_pct_s`、`actual_opening_pct`、`actual_opening_mm`；
- `motor_torque_limit_nm`、`constraint_active`；
- `tactile_age_ms`、`pair_delta_ms`、`fault`。

## `direct_force` 配置

| 配置项 | 单位 | 作用 |
| --- | --- | --- |
| `admittance_mass` | — | 虚拟质量，越小越快改变运动方向 |
| `force_gain_pct_s2_per_n` | %/(s²·N) | 力误差到虚拟加速度的增益 |
| `free_damping_s_inv` | 1/s | 自由空间阻尼 |
| `contact_damping_s_inv` | 1/s | 随接触程度连续加入的阻尼 |
| `force_rate_damping_per_n` | 1/N | 力快速上升时增加的制动阻尼 |
| `force_rate_filter_time_constant_s` | s | 力变化率滤波时间常数 |
| `max_close_speed_pct_s` | %/s | 连续控制的闭合速度饱和值 |
| `max_open_speed_pct_s` | %/s | 连续控制的开向速度饱和值 |
| `motor_kp` / `motor_kd` | — | 达妙 MIT 内层位置—速度增益 |
| `motor_torque_limit_nm` | N·m | 固定设备执行力矩限幅，不是对象力错误门禁 |
| `slip_target_multiplier` | — | 启用滑移控制时内部目标力的倍率上限 |

R0 辨识可以用于审计机构能力和选择固定电机力矩限幅，但不是运行使能条件。运行时只保留
标定机械边界、电机力矩限幅和通信/触觉看门狗。
