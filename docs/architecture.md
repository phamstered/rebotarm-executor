# 架构概览

仓库：[`phamstered/rebotarm-executor`](https://github.com/phamstered/rebotarm-executor)。本文整理自 `AGENTS.md`、`CLAUDE.md`、`PLAN.md`，不替代仓库内源文件。

## 固件角色

固件将上位机 ROS 2 命令桥接到 7 路达妙电机，支持整组和掩码 MIT，另有需显式配置并验证的 POS_VEL 模式。节点 `stm32h723_motor_bridge` 回传关节和硬件状态。**ROS / USB 不得阻塞控制与安全任务**。失联与异常输入走 HOLD / DISABLE 等保护路径。

后续优化建议、测量方法与验收条件见[ROS 2 与 FreeRTOS 七轴控制优化方案](./ros2-freertos-performance)。

关节顺序与 CAN 映射见 [ROS 2 接口](./ros2-interface)。首轮配置使用 `active_joint_mask=0x7F`（`ESC_ID=0x01..0x07`，`MST_ID=0x11..0x17` → joint1..joint6 与夹爪）；完整控制前须逐轴核对实机地址、方向、零点与传动换算。

电机任务按连续反馈 ID 直接定位轴，启动和运行时通过同一入口记录驱动状态及实测使能掩码。
检测到选轴外的使能反馈时保留整臂停机处理。详见 [FDCAN 接收](./fdcan-integration)。

## 目录分层

| 路径 | 职责 |
|------|------|
| `Core/Src/`、`Core/Inc/` | 应用启动与 FreeRTOS 任务、中断、MSP |
| `User/` | Damiao / FDCAN 等项目模块（`bsp_fdcan`、`damiao_protocol` 等） |
| `USB_DEVICE/` | USB CDC 设备栈 |
| `vofa+/` | 遥测 / Vofa+ 波形相关 |
| `docs/` | 技术说明与本 VitePress 站点源 |
| `scripts/` | `flash.sh`、监控、micro-ROS 负载脚本，以及 `test_clock_sync.c` 主机校时测试 |
| `Drivers/`、`Middlewares/`、`.ioc` 生成文件 | 厂商 / CubeMX 管理，勿随意重排 |

CubeMX 生成文件中的手工修改必须落在 `/* USER CODE BEGIN ... */` 区域内。外设配置优先改 `rebotarm_executor.ioc`，再生成。

## 构建系统

- 根 `CMakeLists.txt`：用户层，可添加自定义源、头文件与宏。
- `cmake/stm32cubemx/CMakeLists.txt`：CubeMX 汇集点，产出 `STM32_Drivers`、`FreeRTOS` 等 OBJECT 库。
- `CMakePresets.json`：`Debug` / `Release`（Ninja + `arm-none-eabi-gcc` 默认工具链）。
- 链接脚本 `STM32H723xG_flash.ld`：1024K FLASH + 560K RAM。

## FreeRTOS 要点

- API：CMSIS-RTOS V2（`osThreadNew`、`osDelay` 等）。
- `Core/Inc/FreeRTOSConfig.h` 配置 heap_4，FreeRTOS 总堆为 32 KiB。
- Tick：1000 Hz；HAL 时间基准用 TIM6（非 SysTick）。
- 调用 FreeRTOS API 的中断优先级数值须 ≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`（工程中为 5）。

默认构建的主要任务如下。`Core/Src/main.c` 创建控制、安全和 micro-ROS 任务，传输层首次打开时创建 USB 发送任务。诊断随 micro-ROS 发布定时器执行。

| 任务 | 优先级 | 当前调度 |
|---|---|---|
| `motorControl` | Realtime | FDCAN1 RX、STOP 请求或停机发送队列排空时唤醒，4 ms 绝对周期下发运动帧，跳过超期周期，零点维护后重定基准 |
| `safety` | High | 每 10 ms 检查反馈、租约和命令超时 |
| `usbTx` | AboveNormal | 空队列等首段通知，积压时按 USB 完成事件连续发送，每批最多 512 B |
| `microros` | Normal | RX 事件或最近截止时间唤醒，同一任务执行订阅、服务、4 ms 发布定时器、探测、校时和会话重建 |

可选 [TRACK 平滑](./ros2-interface#track-位置平滑)在同一电机任务、使能及所有准入检查后、CAN 编码前执行，复用 4 ms 节拍。开启时还会在 TRACK 发帧路径重查原有看门狗。可选[紧凑反馈](./ros2-interface#紧凑反馈)在同一 micro-ROS 定时器内替换高频消息，ROS 2 控制栈在 Jetson 还原原始 JointState。两个功能独立，默认关闭。没有新增 RTOS 任务或 ROS 发布者。

[七轴参数读取](./ros2-interface.md#七轴驱动参数只读快照)沿用现有任务。micro-ROS 服务只接收身份和页号，在短临界区提交或复制结果。电机任务在 STOP、模式处理和失能反馈查询后才可排入一个参数读帧。RX 事件只匹配回包，下一次 4 ms 控制节拍才可能开始下一项。扫描不持有运动锁，新的控制或维护请求优先。168 项的原始字和结果码存放在 RAM_D1 的 `.motor_parameters` 段，初始化时显式清零。普通构建使用第二个服务槽，单轴台架保留专用订阅，两种执行器均为 8 个句柄。

## 外设引脚（文档记载）

| 外设 | 引脚 | 功能 |
|------|------|------|
| FDCAN1 | PD0 (RX), PD1 (TX) | 当前电机桥收发 |
| FDCAN2 | PB5 (RX), PB6 (TX) | 已初始化并启动，保留给第二条机械臂。第一条机械臂的七轴只用 FDCAN1 |
| USB OTG HS | PA11 (DM), PA12 (DP) | 内置 PHY，Full Speed，USB CDC / micro-ROS 传输 |

FDCAN 与 USB 细节见 [FDCAN 集成](./fdcan-integration)、[Vofa+ USB CDC](./vofa-usb-cdc-integration)。控制侧实际使用的总线模式与周期以 [ROS 2 接口](./ros2-interface) 为准（例如 7 电机统一 250 Hz、经典 CAN 1 Mbit/s）。

## 与上位机的边界

- 权威接口：[`docs/ros2-interface.md`](./ros2-interface)（本站同页）。
- Session / USB 稳定性验收：[micro-ROS Session 稳定性](./microros-session-stability)。
- 桌面调试控制台见姊妹项目 [`rebotarm-debug-desk`](https://github.com/phamstered/rebotarm-debug-desk)（经 Jetson Bridge / Agent，不在本固件仓库内）。
