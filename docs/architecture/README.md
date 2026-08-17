# 架构文档

- [`target.md`](target.md)：模块化单仓库的目标边界、目录、配置、构建和质量门。
- [`continuous_tactile_force_position_control.md`](continuous_tactile_force_position_control.md)：连续触觉控制设计。
- [`rack_pinion_tactile_force_control_spec.md`](rack_pinion_tactile_force_control_spec.md)：齿轮齿条机构的控制规范。

当前结构迁移遵循“保持控制行为、先建立边界和兼容层”的原则。`dm_gripper` 已成为唯一实现，旧命名空间只转发到同一个模块对象；后续算法改动必须在独立变更中进行。
