# DM Gripper 故障排查

本文只覆盖当前正式运行链路：`dm_gripper`、DM-USB2FDCAN、外部设备标定，以及可选的 Xense GPU 触觉服务。寄存器探针、原始 CAN 示例和历史 `libdm_device.so` 路径已停止维护；新硬件 commissioning 统一在 Tactile Studio 中完成。

## 1. 确认实际加载的 SDK

```bash
python3 -c "import dm_gripper; print(dm_gripper.__version__, dm_gripper.__file__)"
```

如果路径位于 `~/.local/lib/python3.10/site-packages` 且版本不是本次安装版本，用户级旧包正在覆盖系统或 Conda 包。卸载旧包后重新检查：

```bash
python3 -m pip uninstall dm-gripper-sdk
```

视触觉交付应通过 `./run.sh` 启动，避免混用系统 Python 和 `dm_xense`。

## 2. 找不到或拒绝机械标定

SDK 不内置任何电机的 `gripper_calibration.json`。显式传入 `calib_path`，设置 `DM_GRIPPER_CALIBRATION`，或将文件放到：

- `~/.config/dm-gripper/gripper_calibration.json`
- `/etc/dm-gripper/gripper_calibration.json`

当前格式必须包含：

```json
{
  "schema_version": 1,
  "mechanism": "rack_and_pinion",
  "angle_close": 0.0,
  "angle_open": 7.0,
  "stroke_mm": null
}
```

`mechanism` 可为 `rack_and_pinion` 或 `lead_screw`。标定、可选 `HardwareConfig.mechanism` 和摩擦模型三者不一致时，SDK 会在电机运动前拒绝启动；不要通过修改校验代码绕过。

## 3. 找不到或无法打开 DM-USB2FDCAN

先检查物理链路与占用：

```bash
lsusb
```

- 确认适配器、CAN_H、CAN_L、GND、电机供电和终端电阻；
- 退出 DMTool 和其他可能占用适配器的进程；
- 普通用户无权限时安装正式 udev 规则，不要长期用 root 运行机器人程序；
- 多适配器环境为 `Gripper(adapter_sn=...)` 指定序列号。

## 4. CAN 命令超时或电机不响应

当前内置达妙链路要求仲裁域 1 Mbps、数据域 5 Mbps，并使用与部署配置一致的 CAN ID、反馈 ID 和 MIT 模式。

1. 断电检查接线和终端电阻；
2. 确认 DMTool 已退出；
3. 重新上电适配器和电机；
4. 在 Studio 系统诊断页核对连接参数与电机错误码；
5. 仍失败时保存 Studio 诊断结果，不使用已删除的原始 CAN 探针修改寄存器。

底层发送超时属于通信故障。上层不应继续保持旧命令或无限重试。

## 5. 位置方向或开度不正确

不要复制另一台电机的标定。进入 Studio 机械标定工作区，选择实际机构类型并重新完成开闭端点标定。齿轮齿条存在回差时，到位判断允许机械容差，但 0% 和 100% 仍由当前设备端点定义。

## 6. 丝杠摩擦模型无法加载

LuGre 模型是可选的包外设备数据，只能通过 `friction_path` 显式启用。文件必须声明：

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

模型机构必须与机械标定一致。齿轮齿条默认不加载丝杠摩擦前馈。

## 7. `No module named xensesdk`

当前进程没有使用完整触觉环境。回到交付目录执行：

```bash
./install.sh
./run.sh -c "import dm_gripper, xensesdk; print(dm_gripper.__version__)"
```

不要用裸系统 `python3` 运行视触觉示例。仅使用基础位置/转矩控制时不要求安装 XenseSDK。

## 8. GPU provider 不可用

```bash
nvidia-smi
./run.sh -c "import onnxruntime as ort; print(ort.get_available_providers())"
dm-gripper-check-environment
```

正式触觉环境必须包含 `CUDAExecutionProvider`。只出现 `CPUExecutionProvider` 视为部署失败，不做静默 CPU 降级。检查 NVIDIA 驱动、Conda 内 CUDA/cuDNN 和动态库路径；版本基线见[视触觉运行环境](tactile_runtime_environment.md)。

## 9. 触觉序列号不匹配或同步超时

- `left`、`right` 必须与传感器实际安装侧和 `tactile_control.json` 一致；
- 确保没有另一进程直接打开同一 Xense 设备；
- 使用 Studio 共享观察流时，不要同时用 `--direct` 占用相机；
- 检查 USB 链路、GPU 推理负载和 `pair_delta_ms` / `tactile_age_ms`；
- 新传感器必须重新生成验证配置，不能手工把模板的 `validated` 改为 `true`。

## 10. Ctrl+C 或退出卡住

客户程序应使用上下文管理器，并让主线程处理取消：

```python
with Gripper(...) as gripper:
    try:
        run_application(gripper)
    except KeyboardInterrupt:
        gripper.stop_tactile()
```

不要在信号处理器中重复释放 Xense 或 USB。若第一次中断已进入设备释放阶段，等待清理完成；不要连续发送多个 SIGINT。正式示例会在 Xense 初始化后恢复 Python 的 SIGINT 行为。

## 11. 需要提交的诊断信息

报告问题时至少附带：SDK 版本与加载路径、Ubuntu/Python 版本、机构类型、标定文件（移除设备隐私字段）、适配器序列号、CAN 参数、电机错误码，以及触觉场景下的 Xense 序列号、GPU provider、`tactile_age_ms` 和完整异常栈。
