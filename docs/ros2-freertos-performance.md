# ROS 2 与 FreeRTOS 七轴控制优化方案

**第一阶段用现有硬件，保持主机 100 Hz、电机 250 Hz、ROS 反馈 250 Hz。** 先缩短命令在 USB 和控制任务中的等待，再让主机读到更新的反馈。第二阶段独立验证主机 200 Hz、250 Hz。本轮 P0 到 P4 均使用现有 FDCAN1，不改变物理接线。

下文区分原始基线、已实现的测量和待验证目标。核查基线为[固件 72a1814](https://github.com/phamstered/rebotarm-executor/tree/72a1814)、[USB 子模块 a010c23](https://github.com/phamstered/micro_ros_stm32cubemx_utils/tree/a010c23) 和 [ROS 2 d5db167](https://github.com/phamstered/rebotarm-ros2-stack/tree/d5db167)。相较上次分析的 ROS 2 版本，新增了[复位后旧控制器释放前的核验](https://github.com/phamstered/rebotarm-ros2-stack/compare/a923e1e...d5db167)，稳态控制路径未变。现行行为见 [ROS 2 接口](./ros2-interface)。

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

### 1. 先改接收等待和超期调度

- **USB**。[基线传输层](https://github.com/phamstered/micro_ros_stm32cubemx_utils/blob/a010c23/extra_sources/microros_transports/usb_cdc_transport.c#L147-L280)运行时替换 CDC 回调。现有空读会先睡一个 tick，包括零超时。建议入环并发布写指针后通知任务，零超时立即返回，正超时只等剩余预算。以环形区为准，睡前复查，覆盖突发、满环、断连与重连。保留整包丢弃计数、8 KiB RX、16 KiB 异步 TX。当前构建直接编译项目维护的 `USB_DEVICE/App/microros_usb_transport.c`，源自上述固定版本，保留相同的异步发送模型。
- **XRCE**。[通信循环](https://github.com/phamstered/rebotarm-executor/blob/72a1814/Core/Src/freertos.c#L1488-L1531)现为 1 ms spin 预算加固定等待。改为等 RX 或最近的发布、探测、校时截止时间，限制每轮处理量，空闲不忙转，无输入仍按期发布。一个任务串行访问 session。现有校时后已先处理输入，继续保留。分别记录 1 s ping、5 s 校时、服务应答与多话题集中发布的耗时，错开维护操作并限制推迟时间。20 ms ping 和 10 ms 校时是调用参数，均可能跨越 4 ms 发布周期。
- **控制任务**。[唤醒基准](https://github.com/phamstered/rebotarm-executor/blob/72a1814/Core/Src/freertos.c#L110-L129)目前在初始化前设定。初始化及零点维护完成后重新设定基准。正常运行按绝对时刻推进，超期后跳到下一个未来时刻，记录漏拍，不突发补发旧目标。STOP 和超时检查不能随旧目标一起跳过。

### 2. 让反馈立即可用，保持发送节拍

- [接收回调](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/bsp_fdcan.c#L240-L286)每次取一帧，硬件 FIFO 8 槽，软件环可用 15 帧。先记录硬件丢帧、软件溢出、峰值水位和队列年龄。按入口水位有界搬运并合并通知，保证剩余帧能继续处理。短帧、无关 ID 或错误帧不得阻断后续有效数据。
- 用同一个电机任务等待 RX、STOP 或下个发送截止时间。普通 RX 唤醒只解码、更新状态和检查保护，不重跑整套发帧流程。限制每批帧数或时间，连续来帧也要让安全任务运行。与启动及维护共享队列时明确唯一消费者，避免抢走寄存器回复。
- [当前反馈处理](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/motor_bridge.c#L1031-L1088)区分 ISR 搬运时间 `received_feedback_ms` 和处理时间 `last_feedback_ms`。现有安全任务对反馈超时使用后者。先并行统计两种年龄，再单独审核改用接收时间的影响，覆盖旧帧积压和停机证明。发布时记录每轴年龄、缺帧和轴间时差，按实测反馈分布调整 4 ms 发布相位，缺一轴也不能无限等齐。

### 3. 最后缩短临界区

[目前一次控制步骤都在临界区](https://github.com/phamstered/rebotarm-executor/blob/72a1814/User/motor_bridge.c#L1412-L1465)，USB 和 FDCAN 中断均可能延后。先测最长关中断时间。按以下顺序拆分，每步单独做竞态回归。

1. 把纯计算、报文编码移到保护区外。用短临界区复制一致快照并标记代次，避免双缓冲被生产者绕回覆盖。只有电机任务写驱动状态，安全任务可独立置位保护并唤醒电机任务。
2. 仅同一身份、掩码、模式的连续 TRACK 目标允许取最新值。HOLD 边沿、模式切换、租约、零点、恢复及服务请求保序处理，保留现有服务接纳结果和幂等性。STOP 独立锁存并作废在途旧计划，普通目标不能覆盖。
3. 发送前在短保护区内复核代次、STOP、故障、使能、命令与反馈年龄、FIFO 余量，再提交相应批次。区分已入硬件 FIFO 和尚未提交的帧。测试 STOP 恰在编码、排队及部分发送时到达的次序，量出最后一帧旧目标和停机完成时间。

## 四、主机升频与可选优化

| 现有约束 | 实施建议 |
|---|---|
| [JointState 回调](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/src/micro_ros_system.cpp#L788-L825)逐帧构造名称映射 | 缓存验证过的索引，每帧检查名称和长度，重排时重建，缺失、重复和非有限值拒收。量化锁等待与分配次数 |
| [重力补偿](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/src/gravity_compensation_controller.cpp#L178-L216)每拍申请向量并复制参数 | 预分配控制器和模型工作区，参数通过一致快照传递。状态 JSON 在锁外格式化，保留发布终检与复位互斥 |
| [受管启动](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/include/microros_stm32h723_bridge/micro_ros_system.hpp#L220-L248)前 200 ms 有 5 ms 最小发布间隔 | 理想 250 Hz 时相邻写入可能合并成 8 ms 一帧。单测首帧、首个 ACK、激活期与稳态，保留防补发。复用 `~/trajectory_drive_status` 的 `max_publish_gap_us` 和 `gap_end_seq` |
| [静止判定](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/scripts/trajectory_drive_guard.py#L101-L111)需至少 250 ms 样本，[队列](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/scripts/trajectory_drive_guard.py#L171-L172)最多 100 帧 | 离线等间隔零运动输入下，250 Hz 跨 396 ms，通过。400 Hz 跨 247.5 ms、500 Hz 跨 198 ms，均失败。默认保留 ROS 反馈 250 Hz。若另行提频，按时间保留有界历史，500 Hz 至少需 126 帧并留抖动余量，不缩短静止证明 |
| [主机状态超时](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/urdf/rebotarm.arm.micro_ros.xacro#L14-L34)该机械臂配置为 500 ms | 单独测主机回调到 read 的年龄，勿与 MCU 的 TRACK 超时混用。六轴 0x3F 和含夹爪 0x7F 分开测 |

保持 JTC 状态发布、Action 监测、ROS 反馈频率不变，每次只调控制器 update rate。先在模拟 MCU 下测 MIT 加重力补偿、POS_VEL 和切换，再用相同轨迹做受控对照。[现有轨迹冒烟测试](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/test/smoke_trajectory_profiles.py#L160-L189)稳态只要求 1 秒至少 60 帧、最大间隔小于 150 ms。升频另验连续 60 s 实发频率偏差在目标的 ±5% 内，记录每拍间隔 P99、命令应用率和反馈年龄。如升频只增加覆盖或尾延迟，退回上一档。

**紧凑反馈仅在序列化或 USB 排队占主要成本时引入。** 三组七轴数值从 float64 换为 float32，可从 168 B 降到 84 B。整包收益须计入时间、轴顺序、有效掩码、各轴年龄、序号、对齐和 XRCE 开销，实测每秒字节与 CPU。先用回放验证等价性，部署时由 Jetson 复原原有 JointState，避免两套高频流长期并发。保留 HardwareStatus 和 MotorControlStatus 的停机、身份与故障证据。改接口时同步固件、ROS 2、桌面及三端文档，核算实体池并重建静态库。

**轨迹平滑先按 CAN 发帧时刻计算。** 当前逐帧目标没有未来轨迹点。仅有当前目标时使用受限斜坡并量化附加滞后。有显式时间化轨迹段时再试前瞻插补，禁止无界外推。POS_VEL 的 velocity_limit 是速度上限，不能当作有符号轨迹导数。停机、HOLD、所有权变更或超时立即丢弃插补状态。只有额外的本地算法真的消费 1 ms 中间结果，才单独评估定时器触发的 1 kHz 计算。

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
