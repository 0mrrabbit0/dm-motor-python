# 夹爪执行器与机械构型设计

## 分层边界

夹爪运行链路被拆成三个相互独立的选择：

```text
上层位置/限力/触觉控制
          ↓
机械构型：rack_and_pinion | lead_screw
          ↓
电机驱动：damiao | 后续其他驱动
```

`HardwareConfig.motor_driver` 只选择通信协议与电机实现；机械运动学默认由当前设备标定的
`mechanism` 选择。可选的 `HardwareConfig.mechanism` 只做显式一致性校验。两者不能合并，
否则更换电机或只更换传动机构都会迫使上层代码改动。

## 两种机械构型

当前齿轮齿条和丝杠夹爪都是端点标定后的线性平行开合机构。它们共享以下公共坐标：

- `0%`：机械全闭；
- `100%`：机械全开；
- `stroke_mm`：可选的全开物理宽度；
- 正的公共夹持转矩：向内闭合。

`core/kinematics.py` 将公共坐标转换为电机角度、速度和转矩符号。具体电机控制器不再
自行推断齿轮齿条或丝杠方向。若后续加入非线性连杆，只需新增运动学实现，不修改触觉
导纳控制律。

## 控制模式

| 模式 | 行为 | 公共 API |
| --- | --- | --- |
| `position` | 最小急动度轨迹移动到目标开度 | `set_position(percent)` |
| `force_limited_position` | 向目标开度运动，同时限制电机命令力矩 | `set_position(percent, force_limit=...)` |
| `torque` | 持续输出闭合正方向电机转矩 | `set_torque(torque_nm)` |
| `tactile` | 触觉导纳生成连续开度和速度参考 | `grasp_force(target_force_n)` |

`force_limited_position` 的 `force_limit` 单位是电机轴 Nm，不是触觉法向力 N，也不是
触觉“力位混合”控制。

## 丝杠摩擦模型

LuGre 摩擦补偿保留在 `core/control/friction.py`，但不会自动启用。每份摩擦模型必须声明：

```json
{
  "schema_version": 1,
  "mechanism": "lead_screw",
  "model": "lugre",
  "parameters": {
    "fc": 0.168,
    "fs": 0.170,
    "vs": 0.3,
    "sigma0": 1000.0,
    "sigma1": 0.34,
    "fv": 0.002
  }
}
```

加载时会校验模型构型与设备标定。若调用方显式设置了 `HardwareConfig.mechanism`，
它也必须与标定一致。这能防止把丝杠辨识参数误用到齿轮齿条夹爪。模型仅作用于位置轨迹的运动阶段；触觉导纳路径继续使用自己的电机力矩
上限，不叠加 LuGre 前馈。

## 使用示例

```python
from dm_gripper import Gripper

with Gripper(
    calib_path="lead-screw-calibration.json",
    friction_path="lead-screw-friction.json",
) as gripper:
    gripper.set_position(50)
    gripper.set_position(0, force_limit=0.3)
```

机械标定、最大速度测试和日常 commissioning 统一在 Tactile Studio 中完成。
