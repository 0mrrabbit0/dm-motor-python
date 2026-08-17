# 架构文档

- [`target.md`](target.md)：模块化单仓库的目标边界、目录、配置、构建和质量门。
- [`source-code-boundaries.md`](source-code-boundaries.md)：正式代码、独立应用和测试代码的交付归属。
- [`../guides/gripper_design.md`](../guides/gripper_design.md)：齿轮齿条/丝杠机械构型与执行器边界。
- [`../guides/direct_tactile_force_api.md`](../guides/direct_tactile_force_api.md)：当前连续触觉恒力控制律。

`dm_gripper` 是唯一 SDK 实现，不保留旧命名空间或旧控制接口转发。新增能力必须遵守目标依赖方向并通过架构契约测试。
