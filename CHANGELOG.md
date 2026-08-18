# Changelog

本文件记录 DM Gripper SDK 面向使用方的功能、配置和兼容性变化。发布版本遵循语义化版本；尚未发布的变更统一记录在 `Unreleased`。

## Unreleased

### Added

- 新增齿轮齿条与丝杠两种平行夹爪机构策略，统一百分比、毫米、电机角度、速度和转矩方向换算。
- 新增 `MechanismType` 公共枚举；机构默认从每台设备的机械标定读取，`HardwareConfig.mechanism` 可用于显式一致性校验。
- 新增带机构标识的机械标定和 LuGre 摩擦模型 JSON Schema。
- 新增 HAL 电机/触觉接口、驱动注册表及双构型回归测试。
- 新增 DM-USB2CAN 经典 CAN 1M 串口桥驱动，与 DM-USB2FDCAN 自动识别并共用同一套上层控制 API。
- 新增 `studio-gpu` 独立交付规格：通过一键安装器部署 Tauri 桌面应用、私有 Python sidecar、SDK 与固定 GPU 运行时，不再依赖源码仓库或开发工具链。

### Changed

- SDK 仅保留 `dm_gripper` 顶层包，内部按 `api`、`application`、`core`、`hal`、`infrastructure`、`runtime` 和 `presentation` 分层。
- 机械标定和已验证触觉配置不再进入 wheel、Debian 包或交付目录；更换电机、机构或传感器只需生成并选择对应外部设备配置。
- 丝杠 LuGre 摩擦模型保留为显式可选的机构绑定前馈，不再自动加载任何仓库内模型。
- 原 `hybrid` 模式更名为 `force_limited_position`，明确其语义是电机转矩限幅位置控制。
- 视触觉配置中的运行时安全参数由 `controller` 节点更名为 `runtime`。
- Tactile Studio 会从现有标定读取机构，并向后端传递可选摩擦模型参数。
- Tactile Studio 从 `examples` 提升为 `apps/tactile_studio` 独立应用；首次构型选择进入机械标定页面，不再使用启动参数。

### Removed

- 删除废弃的 `dm_motor`、`dm_tactile`、`domain`、`ports` 和 `adapters` 兼容命名空间。
- 删除旧触觉力位接口及其控制器：`grasp_tactile`、`get_tactile_state` 和 `release_tactile`。
- 删除不再使用的 `TACTILE_TORQUE` 模式和 R0 台架辨识功能切片。
- 删除已由 Tactile Studio 覆盖的终端交互工具、原始 CAN 示例和一次性调试脚本。
- 删除未被当前运行时使用的 `libdm_device.so`、C 头文件和重复打包入口；保留实际使用的 `usb_class` 厂商扩展及许可证、校验和。

### Fixed

- 修复默认触觉实时流编码器从错误模块导入而导致共享观察流首次连接失败的问题。
- 修复重新机械标定时丢失 `device_id` 和电机身份元数据的问题。
- 修复 Studio 桌面启动未向后端传递丝杠机构和摩擦模型参数的问题。
- 修复交付示例默认依赖已不再随包提供的机械标定文件的问题。
- 修复触觉交付 profile 会复制构建机传感器序列号和标定偏置的问题；交付目录现在只包含未验证模板。
- 修复触觉安装器引用不存在的 Conda 激活脚本目录，统一使用交付包中的 `runtime/activate.sh` 与 `runtime/deactivate.sh`。

## Release history

正式版本、发布日期和制品校验信息以受保护 Git 标签、云效发布记录及随包 `build-manifest.json` 为准。
