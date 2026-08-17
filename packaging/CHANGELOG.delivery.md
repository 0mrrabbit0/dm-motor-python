# Changelog

## 0.2.1 — 2026-08-14

- 新增 `configure_admittance()` 与 `get_admittance_config()`，支持空闲时原子设置和查询连续导纳参数。
- 新增 `default`、`delicate` 与 `tweezer` 三种导纳调参起点，并允许按字段覆盖。
- 新增独立的 `configure_slip_control()` 与 `get_slip_control_config()` 滑移过滤参数接口。
- 新增导纳配置示例，并同步更新 README 和离线 API 查询网页。

## 0.2.0 — 2026-08-14

- 新增双千觉光子触觉传感器接入与序列号绑定配置。
- 新增未知物体宽度下的连续变阻尼导纳恒力控制。
- 新增运行中目标力更新、实时力控状态、正常释放和停止接口。
- 新增基于触觉标记运动证据的可选防滑目标力自适应。
- 修复 XenseSDK 覆盖 SIGINT 后 Ctrl+C 无法退出的问题。
- 更新为齿轮齿条夹爪最新机械标定：全开角 `7.770275425345234 rad`。
- 新增动态目标力与弹性镊子操作示例。
- 重构离线 API 查询网页，支持全站搜索、参数表、状态和错误码索引。
- 一键安装器改为自动创建或更新 `dm_xense`，统一安装 Python 3.10、CUDA 12.9、cuDNN 9.14、XenseSDK、PyUSB 与本 SDK；新增 `run.sh` 免激活运行入口。
- 安装器强制校验 NVIDIA GPU、驱动、CUDA 12.9、cuDNN 9.14 和 ONNX Runtime CUDA provider，不允许静默降级到 CPU。
- 恢复连续导纳的柔顺受力回退：接触阻尼恢复为 10，移除 4%/s 接触速度上限和强制换向制动支路。

## 0.1.4

- 修复重复全开命令可能持续向机械开限位施力的问题。
- 加入正常控制软件开限位保护。
