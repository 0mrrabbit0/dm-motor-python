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

`v > 0` 表示闭合。`D` 随接触程度和力变化率绝对值连续增大，因此自由空间快速闭合，
接触时自动增加阻尼；力高于目标时 `v` 自然变为负值。接触权重还连续收缩速度与加速度
范围，换向时先制动到零，避免内层 MIT 速度项在正反力矩上限间切换。接触权重快速进入、
按时间常数连续释放；物体撤走后闭合速度限制随权重衰减立即开始恢复，不存在接触丢失
确认或重新搜索阶段。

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

## 导纳参数接口

连接触觉传感器后、开始抓取前，可以选择预设并覆盖个别参数：

```python
from dm_gripper import AdmittanceProfile

gripper.connect_tactile(
    "OG001765",
    "OG001764",
    config_path="tactile_control.json",
)
configured = gripper.configure_admittance(
    AdmittanceProfile.DELICATE,
    contact_damping=16.0,
    max_close_speed=30.0,
)
print(configured)
```

`profile=None` 时，未指定的参数保留 JSON 中的当前值；选择 `default`、`delicate`
或 `tweezer` 时，未指定参数来自对应预设。设置仅在本次触觉连接中生效，不写回 JSON。
任何触觉抓取或释放正在运行时，修改都会以 `ALREADY_ACTIVE` 拒绝，避免控制律中途跳变。

可使用 `get_admittance_config()` 查询当前不可变快照。公开参数只影响外层导纳控制，
不会修改电机 `Kp`、`Kd` 或转矩上限。

| API 参数 | 单位 | 内部配置项 | 作用 |
| --- | --- | --- | --- |
| `mass` | — | `admittance_mass` | 虚拟质量；减小会提高响应速度，也会降低振荡裕量 |
| `force_gain` | %/(s²·N) | `force_gain_pct_s2_per_n` | 力误差到虚拟加速度的增益 |
| `free_damping` | 1/s | `free_damping_s_inv` | 无接触闭合时的阻尼 |
| `contact_damping` | 1/s | `contact_damping_s_inv` | 接触程度增加后连续加入的阻尼 |
| `force_rate_damping` | 1/N | `force_rate_damping_per_n` | 受力快速上升时的附加制动 |
| `force_rate_filter_time` | s | `force_rate_filter_time_constant_s` | 力变化率滤波时间常数 |
| `max_close_speed` | %/s | `max_close_speed_pct_s` | 闭合速度上限 |
| `max_open_speed` | %/s | `max_open_speed_pct_s` | 柔顺回退速度上限 |

完整示例见 `examples/13_admittance_configuration.py`。

## 滑移参数接口

滑移过滤与导纳调参分离：

```python
gripper.configure_slip_control(
    target_multiplier=1.5,
    motion_gate=0.8,
    persistence=0.35,
    probability_threshold=0.75,
)
print(gripper.get_slip_control_config())
```

该设置同样只允许在触觉控制空闲时修改，并且只在当前连接中生效。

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
| `slip_control` | bool | 稳定接触且夹爪低速时，根据持续的动态标记滑移提高内部目标；默认关闭 |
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
| `force_rate_damping_per_n` | 1/N | 力快速上升时增加制动阻尼；受力下降和回退不额外阻尼 |
| `force_rate_filter_time_constant_s` | s | 力变化率滤波时间常数 |
| `max_close_speed_pct_s` | %/s | 连续控制律闭合速度上限 |
| `max_open_speed_pct_s` | %/s | 连续控制律张开/受力回退速度上限 |
| `motor_kp` / `motor_kd` | — | 达妙 MIT 内层位置—速度增益 |
| `motor_torque_limit_nm` | N·m | 固定设备执行力矩限幅，不是对象力错误门禁 |
| `slip_target_multiplier` | — | 启用滑移控制时内部目标力的倍率上限 |
| `slip_motion_gate_pct_s` | %/s | 允许滑移增力时的最大夹爪运动速度 |
| `slip_persistence_s` | s | 动态滑移必须连续存在的时间 |
| `slip_probability_threshold` | — | 动态标记滑移触发阈值 |

力控运行时只依赖设备标定、配置的电机力矩/速度边界以及通信和触觉看门狗，不读取额外的
commissioning 通过标记。新硬件的能力确认流程后续统一由 Studio 提供，并将审核后的结果
显式写入设备配置。
