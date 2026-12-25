# 构建与烧录

命令摘自仓库 [`AGENTS.md`](https://github.com/phamstered/rebotarm-executor/blob/main/AGENTS.md) / [`CLAUDE.md`](https://github.com/phamstered/rebotarm-executor/blob/main/CLAUDE.md)。需本机已安装 `arm-none-eabi-gcc`、CMake、Ninja，以及 ST-Link 或 OpenOCD（烧录时）。

## 配置与编译

```bash
# Debug（默认开发构建）
cmake --preset Debug
cmake --build build/Debug

# Release（优化 / 时序 / 链接相关变更时建议再编一次）
cmake --preset Release
cmake --build build/Release

# 优先执行速度，保留调试符号
cmake --preset Performance
cmake --build --preset Performance

# 清理 Debug 产物
cmake --build build/Debug --target clean
```

产物为 `rebotarm_executor.elf`（在对应 `build/` 目录下）。工具链文件在 `cmake/`：

- `gcc-arm-none-eabi.cmake` — 默认，要求 `arm-none-eabi-gcc` 在 `PATH` 中
- `starm-clang.cmake` — ST Clang（需在 `CMakePresets.json` 中切换 `toolchainFile`）

## Performance 构建

| 预设 | 本工程 C/C++ 优化选项 | 启动时开启指令缓存 | 默认七轴 POS_VEL |
|---|---|---|---|
| Debug | `-O0 -g3` | 否 | 关闭 |
| Release | `-Os -g0` | 否 | 关闭 |
| Performance | `-O2 -g2 -fno-strict-aliasing -fno-fast-math` | 是 | 关闭 |

`Performance` 用 GCC 和 `RelWithDebInfo`，保持有限值检查，不更改已生成的
`libmicroros.a`。启动在 MPU 和 HAL 初始化后、外设和调度器启动前调用
CMSIS 的 `SCB_EnableICache()`。项目所用 CMSIS 会先失效指令缓存并执行屏障。

USB CDC 收发环在开启优化且未选择尺寸优先时使用独立的[分块复制](./ros2-freertos-performance#usb-tx-replay)。
当前 Debug、Release 继续使用动态长度 `memcpy`。不替换全局 libc。
数据缓存、DMA、时钟、内存布局与任务优先级保持原配置。可用
`cmake --preset Performance -B build/PerformanceNoICache -DSTM32_ICACHE=OFF`
隔离指令缓存的影响。再次配置对照组时仍须显式传入 OFF。

```bash
# 两个独立目录，均只编译，不访问板卡
./scripts/flash.sh --performance --build-only
./scripts/flash.sh --performance --posvel-seven --build-only
python3 scripts/test_performance_build.py
```

普通镜像在 `build/Performance`。显式七轴镜像在
`build/PosVelSevenPerformance`，仍需核实七轴资格与限位。实际刷写七轴镜像还需
`--serial`。脚本不允许把 `--performance` 与 `--bench-joint7` 混用。
回退时去掉 `--performance`，保留现场原有的能力配置，并在重新上电或复位后复查身份与停机证明。

## 烧录

```bash
./scripts/flash.sh            # 重建 Debug 并通过 ST-Link 烧录
./scripts/flash.sh --openocd  # 改用 OpenOCD
```

`flash.sh` 写入地址 **`0x08000000`**。烧录前确认目标 MCU、探针与地址；错误目标可能导致变砖或写错芯片。

`--build-only` 只构建，不访问探针；`--serial SERIAL` 可指定已核对的探针。
`--bench-joint7` 必须同时给出 `--position-min`、`--position-max`、
`--velocity-max`，刷写时必须指定 `--serial`。台架构建固定使用
`build/BenchJoint7Debug`，参数在脚本重新配置时显式传入，不依赖旧 CMakeCache。
默认调用仍构建 `build/Debug`，并显式关闭台架选项。
窗口只属于本次现场验证，命令例子与只读诊断见[接口文档](./ros2-interface#joint7-bench-image)。

首次启用新接口固件时，micro-ROS 实体创建顺序可能与旧固件不同。仅在机械臂
已经 DISABLE 后，停止对应串口的 Agent 至少 5 秒再启动，让旧会话销毁并重建。
重新检查 JointState、HardwareStatus 和 MotorControlStatus 的类型与字段，不能
沿用重启前反馈或仅凭 Topic 名存在判断通信正常。
旧实体映射可能把 JointState 数据解释成 HardwareStatus，出现非法 mode、关节
掩码或故障码；先核对类型与会话，不将这些错解字段当成真实电机故障。

## 遥测与会话检查

```bash
# USB CDC 电机遥测（需 Python pyserial）；参数为秒数
./scripts/monitor_motor.sh 30
```

无运动的 100 Hz XRCE 负载与 Agent 重连检查见 [micro-ROS Session 稳定性](./microros-session-stability)。接口与故障码见 [ROS 2 接口](./ros2-interface)。

## 测试约定

仓库当前无 CMake / ctest 单元测试目标。CI 在交叉编译前用主机 `cc` 运行
`scripts/test_clock_sync.c`（命令见 [micro-ROS Session 稳定性](./microros-session-stability)）。
每次变更至少保证 **Debug 能编过**；涉及优化、时序或链接行为时再编 Release。硬件相关改动请在 PR 中写明板级配置，并附 FDCAN / 电机 / USB CDC 的观察结果或串口摘录。
