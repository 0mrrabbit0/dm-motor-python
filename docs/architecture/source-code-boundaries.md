# 源码边界与交付归属

本文定义正式产品代码、独立应用、开发辅助代码和纯测试代码。`src` 下只允许存在一个 Python 包：`dm_gripper`。

## 唯一 SDK 包

```text
src/
└── dm_gripper/
    ├── api/             # 客户 API、参数、结果和异常
    ├── application/     # 抓取、同步、记录和数据流用例
    ├── core/            # 控制律、机械运动学、状态和纯算法
    ├── hal/             # 硬件接口、厂商驱动和注册表
    ├── infrastructure/  # 配置与文件持久化
    ├── runtime/         # 硬件装配和维护命令
    ├── presentation/    # 可视化数据与 Studio 协议边界
    └── cli/             # 正式命令行入口
```

依赖方向为：

```text
api -> runtime -> application -> hal/interfaces + core
          \----> hal/drivers -> hal/interfaces + core + infrastructure
          \----> infrastructure
presentation -------------> application/core
```

不保留其他顶层 Python 命名空间，也不提供旧导入转发。客户新代码和仓库内代码全部从 `dm_gripper` 进入。

## 层级和交付范围

| 位置 | 职责 | 正式 SDK wheel |
| --- | --- | --- |
| `src/dm_gripper/api` | 稳定客户接口 | 是 |
| `src/dm_gripper/core` | 硬件无关算法和模型 | 是 |
| `src/dm_gripper/application` | 产品用例 | 是 |
| `src/dm_gripper/hal/interfaces` | 设备抽象协议 | 是 |
| `src/dm_gripper/hal/motor` | 按厂商分组的电机驱动 | 是 |
| `src/dm_gripper/hal/tactile` | 按厂商分组的触觉驱动 | 是 |
| `src/dm_gripper/hal/registry.py` | 驱动注册与选择 | 是 |
| `src/dm_gripper/infrastructure/config` | JSON、标定和摩擦模型持久化 | 是 |
| `src/dm_gripper/runtime` | 装配与工程运行时 | 是 |
| `src/dm_gripper/presentation` | 可视化和 Studio 数据边界（触觉依赖延迟导入） | 是 |
| `apps/tactile_studio` | 独立桌面产品、启动器与专属后端 | 独立 Studio 制品 |
| `examples` | 可运行 API 示例 | 由 profile 显式选择 |
| `tests` | 纯测试、夹具和故障注入 | 否 |

## 模拟代码

正式 SDK 源码不包含模拟传感器。Studio 的无硬件预览实现位于
`apps/tactile_studio/backend/dm_gripper_studio/simulation.py`，只随 Studio
应用交付，不从 `dm_gripper` 公共 API 导出，也不会在 Xense 连接失败时自动接管。

## 自动约束

架构契约测试负责保证：

- `src` 下只有 `dm_gripper`；
- `hal` 只包含接口、驱动与驱动注册，不混入文件持久化；
- 正式 SDK 不包含 mock/fake 测试设备；
- 产品代码不导入已删除的旧命名空间；
- `core`、`application`、`hal/interfaces` 和 `api` 遵守依赖方向；
- Studio 只能通过版本化 SDK 边界访问数据；
- 测试和开发工具不会被打入客户 wheel。

新增功能必须进入现有分层，不能通过新建顶层包绕开边界。
Studio 的启动器固定属于 `apps/tactile_studio/launch.py`；不得放回 `examples`，也不得把
commissioning 选项设计成普通 SDK 示例参数。

## 硬件扩展规则

- `hal/interfaces/GripperActuatorPort` 表达上层真正需要的开合、力矩、状态、标定和触觉参考能力，不暴露 CAN 帧或厂商控制模式。
- `core/kinematics.py` 独立表达齿轮齿条与丝杠传动；机械构型不编码进电机驱动名。
- `hal/interfaces/TactileSensorPort` 表达单个触觉设备的生命周期、采样、输出选择和健康状态，不依赖 XenseSDK 类型。
- 每个厂商驱动只负责协议转换、驱动异常转换与资源释放；控制策略仍位于 `core`/`application`。
- `hal/registry.py` 是驱动选择入口。`HardwareConfig` 传递驱动名称、厂商专属选项和可选机构一致性校验，业务代码不直接实例化厂商类；默认机构仍以设备标定为唯一事实来源。
- JSON、标定和摩擦模型不是物理硬件，统一位于 `infrastructure/config`。
- 标定与摩擦模型必须声明机械构型；运行时拒绝跨构型加载。
