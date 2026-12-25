# ROS 2 与 FreeRTOS 七轴控制优化方案

**第一条机械臂的全部七轴只用 FDCAN1，FDCAN2 保留给第二条机械臂。** 保持主机默认 100 Hz、电机 250 Hz、ROS 反馈 250 Hz。先缩短命令在 USB 和控制任务中的等待，再让主机读到更新的反馈。主机 200 Hz、250 Hz 单独验证，不改变物理接线。

### 区分固件构建和传输改动

使用[速度构建](./build#performance-构建)时，对照组和候选组使用同一静态库、反馈格式、驱动资格和 DWT 开关。
先在相同优化级别比较 `STM32_ICACHE=OFF/ON`，再固定构建比较传输改动。
测试臂保持支撑和禁用，先确认唯一反馈源、无其他命令源、无租约且关停已核验。
短测每档最多 180 秒，保存失败记录及冻结末序号。单次短测不能替代长期验收或运动测量。
板端单独比较 `usb_wake`、`publish_work`、`can_rx_queue` 和 `period`。
不同编译选项的固件尺寸变化不能作为延迟改善的证据。

下文区分原始基线、已实现的 P0 至 P4、离线验证和待实测的硬件目标。核查基线为[固件 72a1814](https://github.com/phamstered/rebotarm-executor/tree/72a1814)、[USB 子模块 a010c23](https://github.com/phamstered/micro_ros_stm32cubemx_utils/tree/a010c23) 和 [ROS 2 d5db167](https://github.com/phamstered/rebotarm-ros2-stack/tree/d5db167)。相较上次分析的 ROS 2 版本，新增了[复位后旧控制器释放前的核验](https://github.com/phamstered/rebotarm-ros2-stack/compare/a923e1e...d5db167)，稳态控制路径未变。现行行为见 [ROS 2 接口](./ros2-interface)。

## 一、用什么衡量提升

主指标是**从主机发布命令到 STM32 发完最后一个选中轴控制帧的 P99 延迟**，以及**主机控制器读取反馈时，最旧选中轴的样本年龄 P99**。前者反映指令传递，后者反映控制器用到的信息有多旧。机械响应另用相同轨迹、负载和限幅下的跟踪误差、相位滞后、速度波动和停止距离评估。

| 优化目标 | 建议的第一轮判据 | 如何决定下一步 |
|---|---|---|
| 命令到达、反馈新鲜度 | 与同工况基线比，两项 P99 均降低 30% 为目标，50% 为挑战值 | 分段定位剩余等待，不能用 topic 平均频率代替 |
| USB 唤醒 | RX 入队到读取的 P99 先争取低于 0.2 ms，另测完整命令到回调 | 只有同一指标前后实测比达到 10 才报告局部 10 倍 |
| 控制确定性 | 记录超期、跳拍和最大间隔，目标为正常负载下每拍在 4 ms 内完成，无补发、无溢出 | 同时看 STOP 耗时、反馈过期和故障计数，任何保护退化都回退 |
| 主机升频 | 稳态从 100 到 200 Hz，再评估 250 Hz，分别为 2 倍和 2.5 倍更新密度 | 新增有效控制帧、反馈年龄或跟踪效果必须有可重复收益 |

以上均为待验证的工程目标。即使每毫秒计算一次轨迹，单路 250 Hz 也只会每 4 ms 发出一个目标。计算次数、总线吞吐和闭环延迟的倍率不能相乘。

### 已知证据及其局限

- [历史无运动测试](./microros-session-stability)在 100 Hz 全零 DISABLE 下收到约 250.4 Hz 的 JointState。驱动关闭时有 STOP 和反馈轮询，不能用该结果代表七轴持续 TRACK。
- 复核 2026-11-28 的 `joint1-unlocked-test.jsonl`，筛选单轴 POS_VEL 租约 11，546.19 s 内有 27,476 条命令，约 50.30 Hz。按序号匹配首条 HardwareStatus 得 26,099 对，源时间戳差 P50 为 7.12 ms、P99 为 13.52 ms，个别差值为负。两个设备的时钟误差及匹配偏差使其只适合作为历史线索。
- 1,377 个未单独出现在快照中的序号里，1,347 个在 4 ms 内有下一条命令。状态源时间戳间隔 P99 为 6 ms，记录器到达间隔 P99 为 38 ms。需区分覆盖、传输、采集批处理和真丢失。原生客户端的[20 ms 续发](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/rebotarm_native_core/upstream/include/easy_debug_bridge/motor_control_core.hpp#L133-L155)和 [100 Hz 控制器](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/config/arm_controllers.yaml#L1-L33)须分组测试。

## 二、先补齐测量

| 观测点 | 采集位置 | 能证明什么 |
|---|---|---|
| T0 | Jetson 的 read / update / write 分段，实际 publish 前后 | 发布周期、计算、锁等待和发布开销 |
| T1 | USB CDC 完整包入环、任务取出、XRCE 完整消息可用 | 区分唤醒等待与组帧耗时，USB 包和 ROS 命令不保证一一对应 |
| T2 | 固件命令校验返回 | 记录接纳、拒绝原因和序号。现有 `last_command_sequence` 到此为止 |
| T3 | 电机任务选取命令、各轴入 TX FIFO | 记录本拍采用的序号、被覆盖命令、重复使用及部分发送失败 |
| T4 | CAN 分析仪或带标记且验证过的 TX 完成事件 | 分开记录首轴、末轴和轴间偏差。HAL 入队成功只算 T3 |
| T5 | 逐轴反馈上总线、ISR 搬运、任务解码 | 区分中断等待和排队。达妙反馈不回显 ROS 序号，不能把下一包当作执行回执 |
| T6 | 反馈快照生成、ROS 发布、USB TX 完成 | 分辨数据年龄与发布延迟。现有消息时间戳在发布回调生成 |
| T7 | Jetson 订阅回调和下一次硬件插件 read | 结果以控制器取用时刻为准，单列回调到 read 的等待 |

1. 用 `boot_id / control_epoch / source_id / lease_id / sequence` 中适用的字段区分控制流，再加本地周期号、总线、轴号和有效掩码。统计发出、接纳、拒绝、被新目标覆盖、未完成整批及无法关联的数量，禁止只报告成功样本。用模拟驱动带标记回放校验链路，实机报告反馈年龄和机械跟踪，不推断每个电机的执行时刻。
2. Jetson 用单调时钟，MCU 用 DWT 周期计数器或已校准的自由运行计时器。480 MHz 下 32 位周期计数约 8.95 s 回绕，短段用无符号差，长测扩展计数。跨设备用共同触发和同步采集校准偏移与漂移，记录不确定度。精度不足时只报同钟分段和主机同钟往返，不累加各段 P99。按会话、时钟代次、模式和启动阶段分桶。
3. 每段输出样本数、P50、P95、P99、最大值和超期数。用 RAM_D1 固定容量环形记录和直方图，显式初始化，低频导出，记录丢样数。ISR 和控制任务不打印、不分配、不等待 ROS。先比较开关测量时的扰动。第一版用本地读取，保留 24 项诊断 v2 布局。
4. 当前两路 `TxEventsNbr=0`，发送使用 `FDCAN_NO_TX_EVENTS`。优先外部采样。若启用 TX Event FIFO，需处理标记回绕、丢事件及共享 RAM 布局。按[当前 HAL](https://github.com/phamstered/rebotarm-executor/blob/72a1814/Drivers/STM32H7xx_HAL_Driver/Src/stm32h7xx_hal_fdcan.c#L6142-L6169)，一号口增加 N 个事件，其余配置相同时二号口偏移至少为 `65 + 2 × N` 个 32 位字。

### P0 采集和解码

默认关闭。使用相同编译器及静态库，分别记录普通构建和计时构建的干扰。采集不新增 ROS 实体，未改 24 项诊断、看门狗或 CAN 消息 RAM。使用调试器前必须先确认输出已经关闭、机械臂有支撑且不再依赖 MCU 维持安全。**禁止对带载控制器断点、暂停或边运行边导出。**

```bash
cmake --preset Debug -B build/TraceDebug -DMOTOR_TIMING_TRACE=ON
cmake --build build/TraceDebug
# 在已安全停机且内核暂停的目标上，用匹配 ELF 的 GDB 执行
# dump binary memory timing.bin &motor_timing_trace (&motor_timing_trace + 1)
python3 scripts/decode_motor_timing.py timing.bin --csv events.csv
python3 scripts/decode_motor_timing.py candidate.bin --baseline timing.bin
```

- 上电初始化 DWT 和 RAM_D1。32 位字段按小端排列，8192 条环形记录配 15 组累计直方图，当前占 231712 B。导出前避免复位。跨环仅保留最近 events，`written` 和 `overwritten` 以及各事件累计计数覆盖整个运行期。解码器拒绝无效时钟、截断、未提交记录及计数不一致。直方图分位数取桶上界与实测最大值中的较小者，末桶取最大值。`ambiguous` 为 HAL 毫秒间隔可能覆盖一次或多次 DWT 回绕的样本数，单列且禁止自动比较。DWT 会受暂停、休眠影响，不跨断点做延迟比较。
- CSV 为 serial、tick_ms、cycles、event、sequence、a、b。USB 记录长度与占用，`usb_wake` 为环从空到有数据至任务开始取字节。回调以命令序号记录类型 1/2/3（整组、掩码、V2）与模式。`reject` 给出错误值及错误域 1（电机 fault）或 2（V2）。接纳前的 identity、owner 分别为 boot_id、source_id 低/高 32 位，stream 为 epoch、lease。accept 与 select 为模式、掩码。跨复位、换主和会话分组，环头缺少关联记录则标为未知。
- `can_queue` 记录 CAN ID 和 HAL 入队结果，含维护和 STOP。仅 `axis_queue` 是正常目标入队，给出从零起的轴号与 CAN ID。batch_ok / batch_fail 给出应发和已入队的掩码，repeat 表示重复选用，overwrite 表示首次完整入队前被更新。first_batch 只测接纳到首次整批入队。stop_wait 是一组可合并停机请求开始至任务观察到 FIFO 已空的时间，仍须独立等待七轴关闭证明。T4 仍需外部同步 CAN 分析仪。
- `can_rx_queue` 从 ISR 入队算到任务取帧。`decode_to_snapshot` 按有效轴分别累计，不能推断最旧轴的 P99。反馈记录为轴号和接收时刻，不回填命令序号。publish_work 包括当轮所有发布，USB 完成回调只表示分块完成。其余指标覆盖控制周期与耗时、临界区、spin、命令回调、ping、校时和服务回调。开启测量会引入少量额外指令及日志槽预留时的短暂中断屏蔽。长期直方图包括启动和维护，分阶段比较须保留对应窗口的原始记录。
- Jetson 上用 [ROS 2 P0 计时服务](https://github.com/phamstered/rebotarm-ros2-stack/pull/163) 读取 read、update_window、write、锁等待、发布周期与反馈使用年龄。无运动同钟往返按[会话压测](./microros-session-stability)记录。三种测量不可直接相加。

## 三、单路 250 Hz 的改造顺序

```text
Jetson 控制循环 → Agent → USB RX 中断 → micro-ROS 任务
                                             ↓ 校验与接纳
                              连续目标 / 有序操作 / STOP 锁存
                                             ↓
CAN RX 中断 → 带时间戳的队列 → 电机任务 ← 安全任务与看门狗
                                ├─ 反馈到达时解码，更新各轴年龄
                                ├─ 到达发送时刻才下发运动帧
                                └─ 一致的反馈快照 → ROS 发布 → Jetson read
```

### USB TX 分片回放 {#usb-tx-replay}

单个 XRCE 写端先复制分片并发布队尾，再读取当前队头。若队头已经到达原队尾，立即通知
`usbTx`。这样也涵盖复制期间上批刚发完的情况。其余积压分片由发送任务在完成中断后
自行续发。首段没有合并等待时间，BUSY 或超时保留原队头。队尾发布和队头复查使用 C11
顺序一致原子操作，与发送端的完成、复查配对。

从连续 DWT CSV 提取入队长度和入队后深度，回放时跳过开头不完整的突发。

```bash
cc -O2 -std=c11 -Wall -Wextra -Werror -pthread -IUSB_DEVICE/App scripts/test_usb_tx.c -o /tmp/usb-tx-test
/tmp/usb-tx-test
awk -F, '$4=="usb_tx_queue"{print $6,$7+0}' events.csv | /tmp/usb-tx-test --replay
```

固件 `5ae78f7` 全零 DISABLE 试验结束后的 1.644 s 尾段含 411 次状态发布。按记录的队深回放
4,747 段、173,831 字节，峰值 574 字节，数据通知请求从 4,747 降至 411。测试用已知字节序列核对
顺序。运行中的任务切换次数、真实 USB 时延和 STOP 响应仍须在目标板上另测。

当前 GCC 9.3.1 的 newlib-nano 在动态长度 `memcpy` 里逐字节复制。速度构建在环尾拆分后，
对 XRCE 帧缓存常见的 42 字节和 USB Full Speed 数据包常见的 64 字节使用常量长度
`memcpy`，其余按 16 字节块和 8、4、2、1 字节余量处理。此路径只用于互不重叠的普通 RAM，
不直接访问外设寄存器。主机用例枚举从 0 到 512 字节及 8191、16383 字节，源与目标各八种地址偏移。

同一占用轨迹下执行七轴 Performance ELF 的 `cubemx_transport_write` 和链接的 FreeRTOS
二值信号量代码。模拟消费者按记录推进队头、立即领取首个令牌，未模拟阻塞等待者和调度。
生产者从 `57ce0a4` 的 1,313,798 条指令降到合并通知后的 1,030,250 条，再到块复制后的
451,640 条。所有入队字节均已核对。

RX 另用非空队列和合成输入，跳过两个 USB 外设函数调用。连续 42 B 的 ISR 入队与任务读出
分别从 219、216 条降到 78、73 条，64 B 从 307、304 条降到 98、93 条。
连续 1 B 从 55、52 条变为 56、53 条。上述指令数仅用于同工具链的离线对照。

### 1. 先改接收等待和超期调度

- **P1 USB。** 构建直接使用 `USB_DEVICE/App/microros_usb_transport.c`。相对[基线传输层](https://github.com/phamstered/micro_ros_stm32cubemx_utils/blob/a010c23/extra_sources/microros_transports/usb_cdc_transport.c#L147-L280)，改成 ISR 整包入环、发布写指针后用静态信号量唤醒。零超时立即返回，正超时只等剩余预算。多包合并、过期信号和会话切换均以实际可读字节为准。保留整包丢弃计数、8 KiB RX 和 16 KiB 异步 TX。
- **P1 XRCE。** [原始通信循环](https://github.com/phamstered/rebotarm-executor/blob/72a1814/Core/Src/freertos.c#L1488-L1531)使用 1 ms spin 加固定等待。当前按最近发布、探测和校时截止时间选择 spin 预算，空闲回退仍可被 RX 唤醒。一个任务串行访问 session。首次诊断和 ping 错相，周期诊断与零点或控制状态碰撞时最多推迟一拍。ping 与校时之后先回到 executor。20 ms ping 和 10 ms 校时是调用参数，实际阻塞时间仍可能超过 4 ms。
- **P2 控制任务。** 初始化结束后建立 4 ms 绝对周期基准，零点维护后重定。任务迟到时只处理一次当前状态，用无符号 tick 差计算下一个未来时刻，漏拍数记入 `motor_missed_periods` 及 skip 事件。10 ms 安全任务独立检查超时，DISABLE 可提前唤醒。

### 2. P2 反馈与停机

#### 七轴反馈的 ARM 指令对照

在相同的 GCC 9.3.1、七轴 Performance、标准反馈、关闭 DWT 条件下，比较 `8f77266` 与
按 ID 直接定位、单次载荷复制及实测使能掩码优化后的 ELF。用 Unicorn 执行
`motor_bridge_service_events`，跳过 `vTaskSuspendAll` 和 `xTaskResumeAll` 两个内核函数。
表中为执行的 Thumb 指令数。缓存、等待周期、外设和任务切换仍需上板计时。

| 模拟输入 | 优化前 | 优化后 |
|---|---:|---:|
| 单个 DISABLED 反馈，轴 1 至 7 | 341～377 | 238 |
| 七轴各一帧 DISABLED | 1,757 | 1,210 |
| TRACK 下七轴各一帧 ENABLED | 1,772 | 1,206 |
| 15 帧反馈跨队尾 | 3,589 | 2,482 |
| 15 帧无关 ID | 2,140 | 922 |

复测时分别保留新旧构建的带符号 ELF，使用同一组选项。脚本依赖仅供离线分析，已在脚本头固定版本。

```bash
./scripts/flash.sh --performance --posvel-seven --build-only
uv run --no-project scripts/benchmark_fdcan_rx.py before.elf build/PosVelSevenPerformance/rebotarm_executor.elf > rx.csv
```

脚本也可只传一份 ELF。共 140 组输入，含 128 种使能掩码、短帧、混合寄存器回复和环回绕。
多份 ELF 会把旧布尔数组统一为使能掩码后逐字节对照电机桥状态。主机 C 用例另验 2,048 个标准 ID、
65,536 组标记字段和 32,512 组 MIT/V2 使能与选轴组合。

#### 接收与停机调度

- [原始实现](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/bsp_fdcan.c#L240-L286)每次中断只取一帧。当前 FDCAN1 按入口水位最多搬运 8 帧，软件环可用 15 帧。中断合并通知，记录 FIFO 丢失标志、环溢出和峰值。短帧和无关 ID 不阻断后续有效回复。详见 [FDCAN 集成](./fdcan-integration)。
- 电机任务等待 RX、STOP、[停机发送 FIFO 排空提示](./fdcan-integration#fdcan1-停机排空)或下个控制截止时间。每次最多消费 15 帧，普通事件不推进使能、寄存器轮询或目标发送。异常反馈可触发 STOP。同一毫秒超过 12 次事件唤醒时优先处理待发 STOP，然后让出一个 tick，累计 `motor_event_throttles`。维护仍由相同任务独占队列。
- `scripts/test_motor_stop_fifo.c` 模拟无 RX、每帧固定 125 µs、调度开销为零，扫描下一截止时刻相距 1～4000 µs 的每个相位。以任务观察到发送排空为终点，7 帧最坏时间从仅靠期限的 4874 µs 降到 875 µs，14 帧从 8749 µs 降到 1750 µs。该模型只隔离软件等待。实机须分别验证 `stop_wait`、线上传输和七轴停机证明，禁止用模型数值推算停止距离。
- [基线反馈](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/motor_bridge.c#L1031-L1088)对普通安全超时使用处理时间。当前收到的正常反馈按 ISR 搬运时间更新 `last_feedback_ms` 和 `received_feedback_ms`，积压旧包不能刷新看门狗。启动和零点维护后的禁用轮询宽限只影响前者，原始接收时刻仍用于停机和使能核验。

### 3. P2 临界区与发送次序

[原来整个常规控制步骤屏蔽可调用 RTOS 的中断](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/motor_bridge.c#L1412-L1465)。现以单核 FreeRTOS 的 `vTaskSuspendAll` / `xTaskResumeAll` 串行化有界解码与发送步骤，允许 USB、FDCAN 和时基中断执行。ISR 只入队并通知，不直接改控制状态。调度暂停区不能调用阻塞函数，零点维护在区外。

控制任务与命令接纳、故障置位仍按任务次序互斥，避免在接纳 STOP 后提交旧的半批目标。已提交硬件的帧不能撤回。FIFO 空和证明起点的采样在短临界区内完成，停机后仍须收到全部七轴严格晚于该起点的 DISABLED 反馈。P0 的 `irq_mask` 在 P2 中只覆盖这一小段，不能据此宣称整个系统的最长关中断时间。测量时联合检查 `step`、`rx_work`、`can_rx_queue`、`stop_wait` 和线侧证据。

## 四、主机升频与可选优化

| 优化前的约束 | 实施与验收要点 |
|---|---|
| [JointState 回调](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/src/micro_ros_system.cpp#L788-L825)逐帧构造名称映射 | 缓存验证过的索引，每帧检查名称和长度，重排时重建，缺失、重复和非有限值拒收。量化锁等待与分配次数 |
| [重力补偿](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/src/gravity_compensation_controller.cpp#L178-L216)每拍申请向量并复制参数 | 预分配控制器和模型工作区，参数通过一致快照传递。状态 JSON 在锁外格式化，保留发布终检与复位互斥 |
| [受管启动](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/include/microros_stm32h723_bridge/micro_ros_system.hpp#L220-L248)前 200 ms 有 5 ms 最小发布间隔 | 理想 250 Hz 时相邻写入可能合并成 8 ms 一帧。单测首帧、首个 ACK、激活期与稳态，保留防补发。复用 `~/trajectory_drive_status` 的 `max_publish_gap_us` 和 `gap_end_seq` |
| [静止判定](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/scripts/trajectory_drive_guard.py#L101-L111)需至少 250 ms 样本，[队列](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/scripts/trajectory_drive_guard.py#L171-L172)最多 100 帧 | 离线等间隔零运动输入下，250 Hz 跨 396 ms，通过。400 Hz 跨 247.5 ms、500 Hz 跨 198 ms，均失败。默认保留 ROS 反馈 250 Hz。若另行提频，按时间保留有界历史，500 Hz 至少需 126 帧并留抖动余量，不缩短静止证明 |
| [主机状态超时](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/urdf/rebotarm.arm.micro_ros.xacro#L14-L34)该机械臂配置为 500 ms | 单独测主机回调到 read 的年龄，勿与 MCU 的 TRACK 超时混用。六轴 0x3F 和含夹爪 0x7F 分开测 |

### P3 受管控制

[主机变更](https://github.com/phamstered/rebotarm-ros2-stack/pull/164)已缓存关节映射、复用重力工作区并缩短状态查询持锁时间。稳定布局回调和重力模型各预热后执行 10,000 次，观测到的 C++ operator new 调用为零，测试不覆盖 DDS、Eigen 的 C 分配和整个控制周期。受管 MIT 与 POS_VEL 可选择 `--control-rate-hz=200` 或 `--control-rate-hz=250`。默认 100 Hz。启动后用 `ros2 param get /controller_manager update_rate` 读回。

保持 JTC 状态发布、Action 监测、ROS 反馈频率不变，每次只调控制器 update rate。先在模拟 MCU 下测 MIT 加重力补偿、POS_VEL 和切换，再用相同轨迹做受控对照。[原始轨迹冒烟测试](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py#L160-L189)稳态只要求 1 秒至少 60 帧、最大间隔小于 150 ms。升频另验连续 60 s 实发频率偏差在目标的 ±5% 内，记录每拍间隔 P99、命令应用率和反馈年龄。如升频只增加覆盖或尾延迟，退回上一档。

在隔离 ARM64 Humble 环境中，真实控制器、JTC 和插件对模拟 MCU 执行目标后各测 60 秒。下表为接收端观测，含 Python 和容器调度。250 Hz 下 MIT 的最长间隔明显高于 100 Hz，当前保留原始默认配置。

| 目标 Hz | MIT 实收 Hz | MIT 间隔 P99 / 最大 ms | POS_VEL 实收 Hz | POS_VEL 间隔 P99 / 最大 ms |
|---|---:|---:|---:|---:|
| 100 | 100.00 | 14.82 / 17.10 | 100.00 | 14.82 / 17.11 |
| 200 | 200.01 | 7.49 / 12.22 | 200.00 | 7.51 / 20.73 |
| 250 | 249.82 | 6.36 / 44.67 | 250.00 | 6.10 / 20.74 |

### P4 构建与验证

两个选项独立且默认关闭。先按仓库 README 更新接口和 micro-ROS 静态库。每次用独立目录对比，保留同一版默认固件用于回退。

```bash
cmake --preset Debug -B build/SmoothDebug -DMOTOR_TRACK_SMOOTHING=ON
cmake --build build/SmoothDebug
cmake --preset Debug -B build/CompactDebug -DMOTOR_COMPACT_FEEDBACK=ON
cmake --build build/CompactDebug
cmake --preset Release -B build/SmoothCompactRelease -DMOTOR_TRACK_SMOOTHING=ON -DMOTOR_COMPACT_FEEDBACK=ON
cmake --build build/SmoothCompactRelease
```

使用 GCC 9.3.1、重建后的 Humble 静态库，普通 Debug 和 Release 的 DTCMRAM 链接占用均为 123856 B。仅平滑为 123952 B，仅紧凑为 124760 B，两者均开启为 124856 B。叠加 DWT 和七轴配置为 125216 B，余 5856 B，额外占用 231712 B RAM_D1。这些数值不能推断运行时堆和栈安全余量。

**[紧凑反馈](./ros2-interface#紧凑反馈)仅在序列化或 USB 排队占主要成本时采用。** 三组七轴数值从 float64 换为 float32，可从 168 B 降到 84 B。整包收益须计入时间、轴顺序、有效掩码、各轴年龄、序号、对齐和 XRCE 开销，实测每秒字节与 CPU。先用回放验证等价性，部署时由 Jetson 复原原有 JointState，避免两套高频流长期并发。保留 HardwareStatus 和 MotorControlStatus 的停机、身份与故障证据。改接口时同步固件、ROS 2、桌面及三端文档，核算实体池并重建静态库。

对 Debug ELF 的 ARM 发布回调注入相同七轴快照和时钟，运行所链接的 micro-CDR 序列化函数，标准载荷 320 B，紧凑载荷 132 B。Humble 端含 4 B 封装分别为 324 B 和 136 B，反序列化后逐字段核对通过。每秒成功发布 250 次时，单条高频反馈流的理论净载荷减少 47000 B/s。未计 XRCE、分片、USB、状态等其他消息或 Jetson 转换成本。转换器接入模拟 MCU 后，250 Hz 设置下两组 60 秒受管控制分别实收 250.00 Hz 和 249.99 Hz。与上表测试的低频控制状态节奏有差异，不能据此归因延迟变化。

**[TRACK 位置平滑](./ros2-interface#track-位置平滑)仅在 CAN 发帧时计算。** 首个有效点直接使用，后续新点在上次输出和当前目标之间取中点，下一拍目标不变则精确到达。模拟 CAN 中目标从 0.25 变为 1.25 rad，首拍编码 0.75 rad。若下一拍改为 −0.25 rad，改从 0.75 走到 0.25 rad，维持 −0.25 时下一拍完成。恒定阶跃多一拍约 4 ms，连续等步长变化的稳态落后约一个步长。以上为目标值，电机运动还受编码、控制律和负载影响。POS_VEL 速度上限保持不变。比较时记录位置阶跃与附加滞后、跟踪误差、停止时间。任一保护或跟踪表现退化时，安全停机后恢复上一配置。

## 五、验收与回退

1. **离线基线。** 同一工具链、静态库和构建选项下比较。运行时钟、V2、模拟 CAN、8 槽 STOP、七轴 profile、joint7 保护、ROS 轨迹静止判定和复位清理测试。新增覆盖断连、序号回绕、超期不补跑、突发 RX、旧反馈、并发 STOP 和部分发送失败。
2. **无运动通信。** 先空闲，再按[会话验证](./microros-session-stability)做 100 Hz × 60 s。JointState 和 HardwareStatus 均持续高于 200 Hz，最大主机空档小于 100 ms，会话代次稳定，spin、ping、发布、USB 溢出及写超时无新增错误。验证实发频率、接纳序号推进、诊断持续更新与故障码。独立测试 Agent 重连、校时失败和时间跳变。
3. **连续负载。** 脚本支持 100、200、250 Hz 和连续 30 分钟。保留全量诊断，核对命令接纳和末帧冻结后的新鲜停机证明。另做模拟七轴满载。
4. **受控硬件。** 记录板卡、固件和主机版本、驱动型号、模式、掩码、总线、轨迹和负载。确认支撑、限位、急停和回退配置后，依次做单轴、六轴、含夹爪七轴。保留默认关闭的 POS_VEL 资格限制。每组基线与候选各重复至少三次，区分启动、稳态、维护和异常，记录最差轮次及所有失败。
5. **逐项交付。** P0 测量，P1 USB 与 executor，P2 单路控制调度与 RX，P3 主机热路径和可选升频，P4 独立可选的平滑与紧凑反馈。若停止证据退化、控制漏拍、故障或溢出增加，停止升频，保留原始记录并恢复上一组通过的配置。

**每一步都保留的控制约束**

- 命令年龄和看门狗使用 MCU 单调时间。TRACK 超过 100 ms 转保护 HOLD，非 DISABLE 超过 500 ms 锁存通信丢失，有已使能轴时 HOLD，否则 DISABLE。主动 MIT HOLD 只接受新鲜合法前馈，保护 HOLD 不重放旧力矩。插补、重发和校时均不得刷新原始命令年龄。
- 维持 V2 身份、掩码、限位和租约检查。输出持续证实关闭时首帧窗口 2 s，首帧后租约超时 100 ms。保留 MIT 整批使能余量复查、POS_VEL 每轴预载和使能成对入队。未知模式全局 STOP 最多 14 帧，按 8 槽分批排空，停机后七轴均收到新鲜 DISABLED 反馈才有 `disabled_verified`。
- 复位后禁止旧控制器继续运动。[旧会话清理](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/scripts/trajectory_shutdown.py#L168-L188)保留身份、锁存保持、禁动、首帧确认和发布序号冻结核验。Agent 重连不解除锁存故障。

### 优化前的离线验证

使用 GCC 9.3.1 和同源码树、同子模块版本的已生成 micro-ROS 库，在独立构建目录完成三组 Debug / Release 链接。默认 Debug 的 DTCMRAM 仅余 7,344 B，joint7 Debug 仅余 5,680 B。下面是静态链接占用，运行时仍需在重连、服务请求及满负载下记录每个任务的最小剩余栈、堆低水位和 CPU 占用。

| 配置 | DTCMRAM，Debug / Release | RAM_D1 | RAM_D2 |
|---|---:|---:|---:|
| 默认 | 123,728 / 123,720 B | 0 B | 26,720 B |
| 七轴 POS_VEL | 123,728 / 123,720 B | 0 B | 26,720 B |
| joint7 台架 | 125,392 / 125,376 B | 12,288 B | 26,720 B |

主机模拟与离线回放可以验证逻辑和资源边界。本轮未烧录、未运行 Agent 或电机，尚无新固件的七轴延迟、抖动或运动性能实测。
