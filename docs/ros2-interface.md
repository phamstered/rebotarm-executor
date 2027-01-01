# STM32H723 micro-ROS 接口文档

本文档是固件 ROS 2 接口的规范性说明，描述当前实现而非规划功能。节点名为
`/stm32h723_motor_bridge`，通过 USB CDC 连接 micro-ROS Agent。话题使用
best-effort QoS，`/stm32/motor_control` 和普通构建的 `/stm32/read_motor_parameters` 使用默认可靠服务 QoS。关节顺序固定如下：

| 索引/掩码 | 名称 | ESC ID | 反馈 ID |
|---|---|---|---|
| 0 / `0x01` | `joint1` | `0x01` | `0x11` |
| 1 / `0x02` | `joint2` | `0x02` | `0x12` |
| 2 / `0x04` | `joint3` | `0x03` | `0x13` |
| 3 / `0x08` | `joint4` | `0x04` | `0x14` |
| 4 / `0x10` | `joint5` | `0x05` | `0x15` |
| 5 / `0x20` | `joint6` | `0x06` | `0x16` |
| 6 / `0x40` | `gripper_finger_left_joint` | `0x07` | `0x17` |

运行时仅在反馈 ID 处于 `0x11..0x17` 时按其与 `0x11` 的差值定位轴。
`enabled_joint_mask` 根据电机状态反馈逐轴更新，收到使能或停机请求本身不会改写掩码。
掩码为零仍须另查 `disabled_verified`、故障和反馈新鲜度。

## Topic 总览

方向均以 STM32 节点为参照。

| Topic | 方向 | 消息类型 | 频率/触发 | 功能 |
|---|---|---|---|---|
| `/stm32/joint_commands` | 订阅 | `microros_stm32h723_bridge/msg/JointCommand` | 上位机周期发送 | 7 关节 MIT 控制命令 |
| `/stm32/joint_commands_masked` | 订阅 | `microros_stm32h723_bridge/msg/JointCommandMasked` | 上位机周期发送 | 掩码 MIT，DISABLE 仍为全局停机 |
| `/stm32/joint_commands_v2` | 订阅 | `microros_stm32h723_bridge/msg/JointCommandV2` | 上位机按租约周期发送 | 已验证的 POS_VEL 轴 |
| `/stm32/joint_states` | 发布 | `sensor_msgs/msg/JointState` | 250 Hz（4 ms） | 默认反馈，位置、速度、估算力矩 |
| `/stm32/joint_states_compact` | 发布 | `microros_stm32h723_bridge/msg/CompactJointState` | 250 Hz（4 ms） | 仅紧凑构建，替代上一行 |
| `/stm32/status` | 发布 | `microros_stm32h723_bridge/msg/HardwareStatus` | 250 Hz（4 ms） | 控制状态与故障码 |
| `/stm32/motor_control_status` | 发布 | `microros_stm32h723_bridge/msg/MotorControlStatus` | 目标约 20 Hz，间隔至少 50 ms | 身份、驱动模式、租约与停机证明 |
| `/stm32/zero_position/get` | 订阅 | `std_msgs/msg/UInt32` | 单次请求 | 按掩码读取输出轴零点偏置 |
| `/stm32/zero_position/set` | 订阅 | `std_msgs/msg/UInt32` | 单次请求 | 按掩码将当前位置设为零点 |
| `/stm32/zero_position/state` | 发布 | `sensor_msgs/msg/JointState` | 结果变化及每 500 ms | 返回 RID54 零点偏置 |
| `/stm32/zero_position/status` | 发布 | `std_msgs/msg/UInt32MultiArray` | 结果变化及每 500 ms | 零点操作状态和逐轴结果 |
| `/stm32/microros_diagnostics` | 发布 | `std_msgs/msg/UInt32MultiArray` | 1 Hz | XRCE session、ping、executor、USB 与时钟同步诊断 |

## JointCommand

版本化消息定义位于 `interfaces/microros_stm32h723_bridge/msg/JointCommand.msg`。静态库生成前由 `scripts/prepare_microros_interfaces.py` 复制到子模块。

```text
std_msgs/Header header
uint32 sequence
uint8 mode
float32[7] position
float32[7] velocity
float32[7] kp
float32[7] kd
float32[7] effort
```

- `header` 当前不参与固件校验；安全超时使用 STM32 单调时钟。
- `sequence` 必须按 uint32 回绕规则严格递增，重复或旧序号被拒绝。
- `position` 单位 rad，`velocity` 单位 rad/s，`effort` 单位 Nm；数组按本文关节顺序排列。
- 非 DISABLE 命令所有数值必须有限，要求 `kp >= 0`、`kd >= 0`。
- 普通与掩码 MIT 使用相同的电机侧前馈上限。joint1–3 为 ±24.3 N·m，joint4–6 及夹爪为 ±6.3 N·m。
  接受 float32 边界。任一轴越限按故障 3 拒绝整帧，不更新序列和命令时间。掩码外仍须全零。
- 电机 MIT 协议本身的增益量程仍为 `0 <= kp <= 500`、`0 <= kd <= 5`。
  超出协议量程的增益在报文编码时会钳制；例如命令 `kd=6` 实际编码为 `kd=5`。
- JointCommand 层不限制 position/velocity；超出对应电机 MIT 编码范围的值会在
  序列化时钳制。命令编码和反馈解码均使用以下型号量程：

| 关节 | 电机型号 | position | velocity | effort/torque |
|---|---|---:|---:|---:|
| joint1–joint3 | DM4340P | ±12.5 rad | ±10 rad/s | ±28 Nm |
| joint4–joint6、夹爪 | DM4310 | ±12.5 rad | ±30 rad/s | ±10 Nm |

MIT 报文只传输归一化后的 16/12-bit 整数，不携带上述量程。固件量程必须与电机
型号一致；例如把 DM4340P 错按 ±5 Nm 编码，会让电机把 1 Nm 命令解释为约
5.6 Nm。12 位整数编码向下取整，固件在负向边界留出一个量化步长，确保解码后仍在限幅内。

上限取 [DM-J4340P-2EC V1.0](https://doc.switch-science.com/media/files/5e033168-99f1-4d2d-b758-e03192a1f071.pdf#page=11)
和 [DM-J4310-2EC V1.1](https://damiao.enactic.ai/assets/files/dm-j4310-2ec-v1.1-zh-5d089e0b013d8e2fc203c5b670008a66.pdf#page=9)
标称峰值 27 和 7 N·m 的 90%。对应额定力矩为 9 和 3 N·m。装机前核对实际型号与版本。
该限制仅约束瞬时前馈，PD 项仍会叠加。固件不按持续时间或温升折算限幅，长期静载必须另核对额定能力。
部署时先停止命令源并确认输出关闭，同步升级主机和固件。旧固件会拒绝超过 10 N·m 的帧并忽略 HOLD 前馈。
原来依赖 HOLD 忽略非零 effort 的发布者必须显式清零不需要的通道。

控制模式：

| 值 | 模式 | 当前行为 |
|---|---|---|
| 0 | `HOLD` | 首次进入锁存实测位置，目标速度 0。主动 HOLD 的每帧更新 kp/kd 和 effort，不重锁位置。 |
| 1 | `TRACK` | 直接执行 position、velocity、kp、kd、effort。 |
| 2 | `RETURN` | 当前与 TRACK 使用相同控制路径；尚未实现自动回零或限速轨迹。 |
| 3 | `DISABLE` | 向所有电机发送 DISABLE；其余数组字段不产生驱动输出。 |

MIT 仅使用模式匹配、无故障且 MCU 接收时间距今不超过 100 ms 的合法前馈。超时、
模式不符或故障时前馈归零。显式 HOLD 也要持续更新；超时从 TRACK 自动进入保护 HOLD
时不会重放旧力矩。RETURN 超过 100 ms 也清零前馈，位置和速度路径保持原逻辑。
非 DISABLE 超过 500 ms 锁存通信丢失故障并
拒绝后续运动命令；新序号的 DISABLE 始终可用。锁存后需要安全回零并重启才能恢复，不能通过 Agent 重连解除。
零点维护执行期间普通 JointCommand 也会被拒绝。

## CAN 控制周期与总线负载

电机控制任务周期为 4 ms（250 Hz）。在 TRACK、RETURN 或 HOLD 且 7 个电机均已
使能时，每周期依次发送 7 帧控制命令，即 1750 条控制帧/s。RX 通知独立唤醒控制任务，
每批最多消费 15 帧，不提前发布周期目标或使能。正常反馈的新鲜度从中断接收时刻算起，
启动和零点维护后的禁用轮询仍有原有的刷新窗口。STOP 可提前唤醒并优先占用可用槽。
运行时 STOP 遇到满队列或等最后一批发完时，FDCAN1 发送 FIFO 空事件也会唤醒控制任务。
事件只触发复查和后续停机处理，常规反馈查询、使能和运动目标仍在控制截止时处理。
任务初始化后建立绝对周期基准，零点操作结束后重建，超期跳到下一个未来截止时刻，不补发旧目标。
FDCAN1 使用经典 CAN、11 位标准 ID、8-byte 数据和 1 Mbit/s 仲裁
速率，不使用 CAN FD/BRS。第一条机械臂的七轴共用 FDCAN1，FDCAN2 保留给第二条机械臂。

标准 8-byte 数据帧连同帧间隔约 111 bit，考虑最坏位填充约 135 bit。因此仅命令
方向负载约为：

```text
7 × 250 × 111 / 1,000,000 = 19.4%
7 × 250 × 135 / 1,000,000 = 23.6%（最坏位填充估算）
```

若每条 MIT 命令触发一条同长度电机反馈，双向合计约 38.9%～47.3%。原 500 Hz
配置在逐命令反馈时约为 77.7%～94.5%，会显著增加仲裁延迟、TX/RX FIFO 积压和
错误重传后的周期抖动，因此 7 电机统一采用 250 Hz。DISABLE 状态不发送周期 MIT
命令，而是每个关节每 50 ms 请求一次反馈；零点维护期间常规控制循环暂停。

FDCAN1 的发送 FIFO 有 8 个槽。关闭轴的反馈轮询只在有空位时入队，未入队的轴
保留原轮询时间。普通和掩码 MIT 启动时，固件先检查全部关节，再按本周期需要
使能或重试的轴数检查空位。若七轴轮询后只剩 1 个空位，七轴使能整批延至后续
周期重新判断，不等待队列排空，也不缓存待重放的使能命令。发送前要求命令及所选
轴实际接收的反馈均不超过 100 ms，且无通信或驱动锁存故障。20 ms 重试间隔从实际入队开始计算，
150 ms 使能超时仍从首次等待开始。STOP 优先，底层发送出错仍报告 8（CAN_TX）。
POS_VEL 继续按每轴预载和使能两帧一起检查空间。

### TRACK 位置平滑

`MOTOR_TRACK_SMOOTHING=OFF` 为默认值。开启后，只处理已接纳、所有选中驱动已使能的 TRACK 帧，按轴在 4 ms 下发时计算。首次或重置后的首个位置直接使用。位置改变时，本拍使用上次提交编码的位置与新目标的中点，约束在两者之间。目标相同则直接完成，连续变化则每拍向最新目标走一半。这里的“相同”按 float32 位置判断，与序号是否更新无关。没有未来轨迹点，不外推，也不额外发帧。

- MIT 仅平滑可编码范围内且 Kp 非零的位置，不改变速度、增益、前馈或编码器饱和行为。零刚度及越出编码范围的目标清除该轴历史。POS_VEL 保持经过校验的正速度上限，精确位置预载、FC 使能和实测 HOLD 原样执行。
- HOLD、RETURN、DISABLE 不使用平滑。切换模式、启停、配置身份/所有者/租约/掩码变化、跳拍、维护、实际故障停机以及超时均丢弃旧历史。发帧前重查原有命令和反馈时效。拒收的外部命令不写入平滑器，平滑器不更新看门狗、接纳序号或租约。
- 只有线上的 HOLD 模式触发 HOLD 锁存。受管 POS_VEL 以 TRACK 维持实测起点或末端目标时，仍遵循 TRACK 规则。恒定阶跃在首个中点后正常还需一拍，连续变目标的滞后需另测。该功能不能替代位置、速度、加速度限制或真实到位判定。

## JointState 与 HardwareStatus

`/stm32/joint_states` 的 `name`、`position`、`velocity`、`effort` 均为 7 项，
单位分别为名称、rad、rad/s、Nm；`header.frame_id="base_link"`。时间同步成功后
使用 Agent epoch，否则时间戳保持无效/零值。velocity 和 effort 反馈使用上表中
对应电机型号的 MIT 量程解码。

### 紧凑反馈

默认 `MOTOR_COMPACT_FEEDBACK=OFF`。设为 ON 时，板端只把高频 JointState 替换为 `/stm32/joint_states_compact`，使用 best effort，发布目标仍为 250 Hz。独立的 HardwareStatus、MotorControlStatus、零点 JointState、维护服务和 24 项诊断保持原样。发布者池总需求不增加。接口在 `interfaces/microros_stm32h723_bridge/msg/CompactJointState.msg`，需与 ROS 2 包同版并重建静态库。

| 字段 | 约定 |
|---|---|
| `format_version`、`stamp`、`clock_generation` | 格式 1，时间与同次 HardwareStatus 相同。未同步时为零，时钟代次同诊断项 22 |
| `boot_id`、`control_epoch` | 与关节快照同一临界区读取，用于匹配独立控制状态 |
| `sequence` | 本次启动内每次尝试发布前递增，uint32 回绕跳过 0，XRCE 重连不重置 |
| `last_command_sequence` | 同一快照内最后接纳的命令序号，不能证明 CAN 已发完或执行 |
| `valid_joint_mask`、`age_ms[7]` | 位 i 对应轴 i。年龄从 FDCAN 中断接收到板端快照，未知或饱和为 65535。仅实际收到、有限、未超 100 ms 且不在零点维护中的轴有效。初始化和维护宽限时间不计为新测量 |
| `position[7]`、`velocity[7]`、`effort[7]` | 固定 float32 数组，顺序同上表，原始电机 rad、rad/s、Nm，含第七轴。源值本来就是 float32 |

在 Jetson 加载配套控制栈后，先确认已支撑、输出关闭、没有其他原始 JointState 发布者，再在启动控制器、桌面或负载测试前运行

```bash
ros2 run microros_stm32h723_bridge compact_joint_state_bridge
```

节点用新鲜的协议 4 MotorControlStatus 核对身份，要求全七轴有效。转换后以 best effort、深度 1 在 `/stm32/joint_states` 发布原名、原单位和原始 stamp，`frame_id` 为 `base_link`。不替换 JointState Broadcaster 的 `/joint_states`，不做夹爪标定或补时间。检查 `ros2 topic info /stm32/joint_states --verbose` 只有一个发布者。身份缺失、无效轴或维护会造成反馈空档。不得同时部署两个转换器或另一路标准发布者。回退前确认安全停机，停止转换器并恢复默认构建，再核验反馈、时钟和独立停机证明。

### Agent epoch 与 `header.stamp`（采集对齐）

固件在每次 session 建好后同步 Agent，运行期间每 5 秒重新同步。
每次 `rmw_uros_sync_session(10)` 必须返回 `RMW_RET_OK`、同步状态为真，
epoch 毫秒为正且整秒不超过 int32 上限，并且本地单调时钟测得调用耗时不超过
20 ms，才更新 ROS 时间映射。失败按 1/2/5 秒退避；最近有效同步可维持 15 秒。满 15 秒后
`clock_state` 变为过期并显式输出零时间戳；此时 `valid` 仍为真，诊断年龄继续累计。
成功建连和 session 退出都会 `microros_clock_reset`，把 `valid` 清掉（年龄变为
`UINT32_MAX`），不能沿用上一 session 的映射。

所有反馈使用同一 ROS epoch 映射：小于等于 100 ms 的纠偏以最多 100 ms/s
平滑应用；更大的前进或回拨直接建立新的 clock epoch，并递增诊断 generation。
不会把 15 秒前进偏差夹持成 15 秒冻结。接收端必须在 epoch 改变后清理相关 TF/
状态历史；不可把 stamp=0 当成「最新时刻」。电机控制、HOLD 100 ms、故障 500 ms
和发布调度继续使用原始单调 tick，不随 ROS 校时改变。

运行时同步与 executor 在同一通信任务串行执行，返回后立即 dispatch 输入缓冲，
不并发访问 XRCE session。10 ms 为 API 等待预算，20 ms 为样本接纳阈值，
并非未经硬件验证的严格 WCET；实际最大耗时和反馈空档由诊断记录。

前置条件：Jetson 的 Agent active、串口独占、系统时间同步已就绪。

确认 stamp 非零（任选其一）：

```bash
# 应看到 sec 接近当前 Unix 时间，nanosec 非长期全 0
ros2 topic echo /stm32/joint_states --once | sed -n '1,12p'

# 连续看几帧：sec 应递增或与主机 date +%s 同量级
ros2 topic echo /stm32/joint_states --field header.stamp
date +%s
```

判定：`header.stamp.sec > 0` 且与主机当前秒数大致同量级（允许秒级偏差）。
`sec == 0` 时不要开 LeRobot / bag 采集；对齐相机帧会失败。
安全逻辑（TRACK 100 ms → HOLD、500 ms → fault 11）用的是 MCU 本地单调时钟，**不依赖** stamp。

`HardwareStatus.last_command_sequence` 在合法命令被接纳时更新，不能据此推断控制任务已经取用、CAN 已发完或电机已执行。多个命令在两次发布之间到达时，状态快照可跳过中间序号。JointState 和 HardwareStatus 的时间戳由发布回调生成，各轴反馈的接收时刻可能不同。

`HardwareStatus` 字段为：

```text
std_msgs/Header header
uint32 last_command_sequence
uint8 mode
uint32 active_joint_mask
uint16 fault_code
```

当前 `active_joint_mask=0x7F`。故障码为 **uint16 十进制枚举**，不可按位解析。
符号名与 `User/motor_bridge.h` 中的 `MotorBridgeFault` 一致。历史辨识文档中的别名见下文「重力辨识会话」。

| 值 | 符号名 | 含义 |
|---:|---|---|
| 0 | `MOTOR_FAULT_NONE` | 无故障 |
| 1 | `MOTOR_FAULT_INVALID_MODE` | 无效模式 |
| 2 | `MOTOR_FAULT_NONFINITE_COMMAND` | NaN/Inf 命令 |
| 3 | `MOTOR_FAULT_COMMAND_LIMIT` | kp/kd 为负或 effort 超限 |
| 4 | `MOTOR_FAULT_STALE_SEQUENCE` | sequence 过期 |
| 5 | `MOTOR_FAULT_INACTIVE_JOINT_COMMAND` | 非活动关节命令（保留） |
| 6 | `MOTOR_FAULT_FEEDBACK_TIMEOUT` | 反馈超时/无效 |
| 7 | `MOTOR_FAULT_DRIVE` | 电机驱动故障 |
| 8 | `MOTOR_FAULT_CAN_TX` | CAN 发送失败 |
| 9 | `MOTOR_FAULT_INIT` | 初始化失败 |
| 10 | `MOTOR_FAULT_ENABLE_TIMEOUT` | 电机使能超时 |
| 11 | `MOTOR_FAULT_COMMAND_LOSS_LATCHED` | 命令丢失已锁存 |
| 12 | `MOTOR_FAULT_ZERO_POSITION_BUSY` | 零点维护忙 |

## 重力辨识会话

[配套控制栈](https://phamstered.github.io/rebotarm-ros2-stack/gravity-identification)负责换姿、采样和拟合。固件沿用现有命令、反馈与看门狗，没有新增辨识模式或消息。[桌面辨识页](https://phamstered.github.io/rebotarm-debug-desk/gravity-identification)也能只读采样和离线复算。

### 普通轨迹会话与辨识服务

Jetson 上的两个 ROS 2 ActionServer 复用已激活的普通七轴轨迹会话。桌面分别启停重力与摩擦服务。启动服务、停止空闲服务和预览都不下发运动。预览给出模型标识、驱动、路径和净空，执行需另行确认。任一时刻只有一个任务可以使用手臂。动作、服务和主机任务租约均止于 Jetson，固件不解析这些字段。

| 普通轨迹驱动 | 到固件的运动命令 | 可执行的辨识 |
|---|---|---|
| MIT | `/stm32/joint_commands_masked` 中的目标位置、速度、增益和受限前馈 | 12 / 24 姿重力，单轴摩擦往返 |
| POS_VEL | `/stm32/joint_commands_v2` 持续发送 `TRACK`、位置和正速度上限，无增益和前馈 | 12 / 24 姿重力 |

**速度字段的含义**　重力辨识的 `speed` 是主机为两姿之间的三次轨迹指定的关节峰值上界，默认 0.5 rad/s。界面允许填写，受 B601 规划速度、加速度和驱动上限约束。POS_VEL 还受当前七轴会话的电机限速约束，低于默认值时按会话上限初始化。修改换姿速度不会切换驱动、重新配置电机或改变已取得的租约。V2 的 `velocity_limit` 仍是正电机限速，静止保持时也不等于实测速度。

**预览与执行**　桌面和 Jetson 按各自收到的六轴源时间反馈检查。每轴相对预览实测起点的偏差允许 ≤ 0.030 rad。短时超速会撤销执行确认，可保留未失效的预览。重新确认前需要 2 s 连续反馈历史，末段连续 300 ms 的速度绝对值 ≤ 0.020 rad/s、角度峰峰值 ≤ 0.002 rad。帧间隔大于 50 ms 会重建历史。出现超过 0.002 rad 的往返行程时另行观察，重力首段按最新实测起点复检，轨迹接缝仍为 0.003 rad。上述检查均在主机执行。

**反馈分辨率**　J4–J6 的 DM4310 反馈按 ±30 rad/s、12 位解码，零附近相邻两档约为 −0.007326 和 +0.007326 rad/s，下一档绝对值约 0.021978 rad/s。速度码本身不能证明负载端位移。可同时核对 16 位角度（±12.5 rad，每档约 0.0003815 rad）、实测力矩和 JTC 参考值。主机保留原始反馈，不据此扩大速度门限或修改电机 PID。

**辨识静稳**　主机按反馈时间戳判断是否可以采样。POS_VEL 的可选连续短窗先检查实测位置稳定，再检查连续低速和完整采样。两种判定都拒绝把超过 0.020 rad/s 的原始反馈帧计入采样。定点保持仍可能有位置环微动。更快的换姿不会放宽静稳条件。详见[主机采样和验证](https://phamstered.github.io/rebotarm-ros2-stack/gravity-identification)。这些参数不进入 STM32 消息，不改变位置环、看门狗、反馈换算或固件限幅。

硬件插件独占命令发布。辨识不认领关节输出，换姿与摩擦往返均由普通 `arm_trajectory_controller` 执行，夹爪保持。取消只请求停止本任务的轨迹，停稳要另外核验。停止运行中的服务先取消并收尾，任务结束、失败或断线都不自动回零、应用参数或重启任务。停止服务与确认电机失能是两个操作。独立支撑机械臂、确认夹爪可释放后，按受管流程核验失能。

POS_VEL 仅在配套七轴配置上可用，须核验支持、选择、使能、验证掩码均为 `0x7f`、七个 `control_modes` 均为 2、启动标识与控制代次一致、控制源和非零租约相符。模型力矩检查不能限制电机位置环的真实输出。DISABLE 会清除租约，原控制源和选中轴可保留。同一次启动的组释放还需匹配原控制源、七轴读回和本次关闭序号。单独的零租约不能证明已经停机。

### 工作台齐平时的主机保护

固定工作台顶面与 `base_link` 的 z=0 齐平。Jetson 用 [MoveIt 工作台模型](https://phamstered.github.io/rebotarm-ros2-stack/worktable)检查自碰撞、环境及关节路径，按实测起点逐段复检。两种任务都保留 `TABLE_Z0_V2` 包络检查。规划采样点的桌面净空下限为 80 mm，运行时对实测位置和控制参考检查 60 mm 底线，覆盖腕部和夹爪。安装底座按固定接触处理。

触发底线时硬件插件冻结参考并锁存保护。MIT 使用 HOLD，POS_VEL 保留原控制源和租约发送定点 TRACK。停稳还需新鲜状态和速度反馈。`gravity_table_hold=true` 是主机状态。此时禁止继续辨识或回零，独立支撑并核验现场后通过受管流程失能。

固件没有工作台几何。离散碰撞检查无法覆盖未建模工具、桌上物体和所有真实接触。发生接触应中止并隔离整批记录，保留日志用于排查。

### 同帧采样

无论采用哪种定位方式，主机均从同一源时刻的 `/stm32/joint_states` 读取角度、速度和 `effort`，用实测角度计算模型重力矩。`effort` 来自电机反馈解码，受编码量化、标定和静摩擦影响。主机不把发送的前馈当成测量，也不从反馈扣除控制项。反馈中没有关节温度，不能据此证明可持续保持。

主机在 JTC 完成后判断采样资格，默认六轴距目标各不超过 0.030 rad。仅受管 MIT 小行程的 12 / 24 姿重力任务允许两种额外选择。`relax_j13=true` 仅将 J1、J3 调到 0.055 rad。`sampling_policy=measured_j123` 要求关闭前者，J1、J2、J3 依次为 0.055、0.040、0.065 rad，其余轴为 0.030 rad。后者在主机上逐帧复检实测姿态碰撞及 80 mm 桌面净空。任一入窗帧超过 0.030 rad 的关节都会标记复核。

这些设置只随主机预览传递，不进入电机命令。原始日志中的策略编号 9 仅用于离线分析。固件消息、MIT 增益与前馈限幅、RETURN 阈值、保护和超时均不变。采集不启用积分。相同的速度、静稳漂移、故障、命令与反馈时效检查仍然适用。

### 主机行程与力矩限制

配套桌面与控制栈提供可选的大行程。主机取各关节 URDF 位置行程中间 90%，再与原有保护区间取交集。两种辨识都默认使用小行程。启用大行程时先在桌面核对端点、起点和全程净空，再单独确认。自动重力最多移动六个臂关节，自动摩擦只往返测试轴。固件接收的消息和控制模式保持不变。

| 关节 | MIT 前馈命令绝对值上限 | 主机自动重力辨识的逐轴独立上限 | MIT 力矩编码量程 |
|---|---:|---:|---:|
| J1–J3 | 24.3 N·m | 28 N·m | ±28 N·m |
| J4–J6 | 6.3 N·m | 10 N·m | ±10 N·m |
| J7 夹爪 | 6.3 N·m | 不参与重力拟合 | ±10 N·m |

MIT 自动重力任务的统一前馈上限默认 10 N·m，最高可填 28 N·m。节点对每轴取任务值、逐轴配置、编码量程和 MIT 前馈命令上限中的最小值。例如填 28 时，J1–J3 实际最多为 24.3 N·m，J4–J6 最多为 6.3 N·m。编码量程、前馈限幅与电机连续额定力矩是三个不同指标。大行程只改变主机目标位置，固件不会据此提高力矩上限。

### 重力回归与补偿

主机将每帧实测关节角代入 B601 静态重力回归矩阵，再按姿态汇总对应的实测力矩，用四折整姿留出法检验 10 个重力组合参数。12 / 24 指不同目标姿态数。J1 绕重力方向转动，不参与重力拟合。静态数据不能独立确定每个连杆的质量、质心和转动惯量。模型标识、拟合结果和原始记录保存在主机。MIT 采集时用名义模型，已学习的修正项和摩擦项暂停。POS_VEL 的重力辨识只读取反馈力矩，普通位置环持续跟踪。

每个已完成的重力采样窗口附带六轴实测力矩标准差、峰峰值、按源时间计算的线性斜率和后半窗减前半窗均值差，以及位置和速度统计。它们供人工复核，不改变拟合样本和权重。短窗内波动小仍可能有静摩擦、接触或慢漂移。中断前的窗口只用于诊断。固件消息、反馈量程、控制模式和增益均不变。

### 摩擦力辨识与运行时补偿

Jetson 在普通 MIT 轨迹会话下向手臂 JTC 提交单轴往返路径，其他臂关节的目标保持在起点。主机暂停被测轴的摩擦补偿，保留当前重力模型，在匀速区间按位置匹配正反向实测速度和力矩，拟合库仑和黏性摩擦。手动只读采样与文件复算均不发送运动。

配套 `gravity_compensation_controller` 可按轴启用摩擦补偿，默认关闭。启用后，控制器根据实测速度计算摩擦项，与重力项合并限幅后发送同一个 `effort[i]`。固件只看合计值，前馈上限、模式、时效和故障检查不变。POS_VEL 没有 MIT 前馈通道。报告与参数更新由主机处理，不能靠固件回读证明某一组参数已生效。

### 命令超时与命令丢失路径

主机须在会话内持续发送合法命令。主机辨识设置的 `timeout_ms` 不能修改以下编译期常量。
即使主机已经收到 Action 结果，只要仍处于非 DISABLE 状态，停发命令也会触发看门狗。

| 常量（固件） | 值 | 行为 |
|---|---:|---|
| `COMMAND_TIMEOUT_MS` | 100 | MIT 前馈清零，TRACK 进入保护 HOLD（不置故障码） |
| `COMMAND_LOSS_LATCH_MS` | 500 | 非 DISABLE 且距上一帧合法命令超过此时长 → 锁存 `fault_code = 11`，若电机已使能则 **HOLD**，否则 DISABLE；之后拒绝新运动命令（仍接受 DISABLE），需安全回零并重启恢复 |

命令丢失后的固件行为摘要：

1. 锁存 `MOTOR_FAULT_COMMAND_LOSS_LATCHED`（11）
2. 若仍有使能轴则进入 **HOLD**，前馈归零，负载下仍可能下垂
3. `HardwareStatus.mode` 反映 HOLD（或未使能时的 DISABLE）
4. 主机读到故障 11 后停止激励。若链路仍通，可发新序号 DISABLE，新的 HOLD 仍会被拒绝

反馈超时（故障 6）等固件保护仍可强制 DISABLE。Action 的取消回执不能替代输出关闭证明。

### 故障码别名（历史草案与现网对照）

草案曾建议十六进制位标志（如 `0x0001 = FAULT_CMD_LOSS`）。**现网固件使用上表十进制枚举，本文不改号。**
ROS Feedback/Result 应 **原样透传** `HardwareStatus.fault_code`。名称对齐如下：

| 草案名（§4.4） | 现网值 | 现网符号 | 会话内建议动作 | 备注 |
|---|---:|---|---|---|
| `FAULT_NONE` | 0 | `MOTOR_FAULT_NONE` | 继续 | 一致 |
| `FAULT_CMD_LOSS` | **11** | `MOTOR_FAULT_COMMAND_LOSS_LATCHED` | abort → HOLD | 草案建议值 `0x0001` **未采用** |
| `FAULT_STALE_SEQUENCE` | **4** | `MOTOR_FAULT_STALE_SEQUENCE` | abort；按现网清序列/重启策略 | 草案建议值 `0x0002` **未采用** |
| `FAULT_MOTOR` | **7** | `MOTOR_FAULT_DRIVE` | abort → HOLD；禁止继续激励 | 草案建议值 `0x0004` **未采用**；驱动故障现网常伴随 DISABLE |
| `FAULT_EFFORT_LIMIT` | **3**（近义） | `MOTOR_FAULT_COMMAND_LIMIT` | abort → HOLD | 现网为 **收命令时** kp/kd 为负或 \|effort\| 超限拒绝，非运行中力矩限幅专用码 |
| `FAULT_VELOCITY_LIMIT` | — | （无固件码） | abort → HOLD | **ROS 侧**（或未来扩展）；勿占用现网 0–12 |
| `FAULT_POSITION_DEVIATION` | — | （无固件码） | 姿态作废或整次 abort | **ROS 侧** |
| `FAULT_GRIPPER_UNLOCKED` | — | （无固件码） | abort（若要求 lock_gripper） | **ROS 侧** |
| `FAULT_SESSION_REJECTED` | — | （无固件码） | 不进入 ARMED | 可选；现网无「拒绝过宽 timeout」码（timeout 不可运行时配置） |

ROS 自检故障可用高位（例如 `0x8000 | local_code`）并在 `message` 说明，避免与固件 0–12 冲突。

现网另有、草案未单列的码（1、2、5、6、8、9、10、12）语义不变；会话中出现时同样应停止激励并按上表/安全策略处理。

### 采样用反馈字段

| 来源 | 字段 | 用途 |
|---|---|---|
| `sensor_msgs/JointState` | `position[i]` | 姿态及重力模型输入 |
| `sensor_msgs/JointState` | `velocity[i]` | settle / capture 门槛 |
| `sensor_msgs/JointState` | `effort[i]` | 测得力矩 τ_meas |
| `HardwareStatus` | `mode` | 确认 HOLD/TRACK |
| `HardwareStatus` | `last_command_sequence` | 链路健康 |
| `HardwareStatus` | `active_joint_mask` | 硬件轴集合 0x7F，独立于预览中选择的拟合关节集合 |
| `HardwareStatus` | `fault_code` | 见上表 |
| `MotorControlStatus` | `boot_id`、`control_epoch`、驱动模式、使能、所有者、租约和序号 | 核实驱动身份、命令归属及状态回读 |

不要求新增辨识专用 msg；字段稳定性要求见下文「修改与兼容性要求」。

## 七轴驱动参数只读快照

普通构建（含七轴 POS_VEL）提供 `/stm32/read_motor_parameters`。单轴 joint7 台架沿用其独立诊断。采集不改变模式、使能、控制租约、故障、零点或 Flash。仅在已可靠支撑、七轴失能时读取。若仍在轨迹保持，先按现场流程完成安全停机。上位机读取操作不会自动停机。

`ReadMotorParameters.srv` 请求只有非零 `snapshot_id`、当前 `boot_id`、`control_epoch`、`command_sequence`（状态中的 `last_command_sequence`）和 `page`。页 0 启动一次扫描，同一标识重复请求不会重启。以相同身份轮询页 1，收到 `READY` 后取完页 1 至 7，每页对应一个关节。响应回显全部身份字段与页号，`duration_ms` 为本轮扫描耗时。只读取同一轮的已完成关节页。状态码依次为 `PENDING=1`、`READY=2`、`BUSY=3`、`NOT_DISABLED=4`、`STALE=5`、`INVALID=6` 和 `ABORTED=7`。

- 接收请求和采集过程中都要求初始化成功、DISABLE 模式、无使能、租约、模式事务、故障或零点维护。最后一次 STOP 已排空，七轴均须提供更新且不超过 100 ms 的真实 DISABLED 反馈。启动停机也可满足读条件，原有运动路径的 `disabled_verified` 要求不变。
- 电机任务先处理安全动作和正常反馈轮询。FDCAN1 发送队列至少还有两个空位时，每 4 ms 最多排入一个标准帧 `0x7FF`，数据为 `ID_L ID_H 33 RID 00 00 00 00`。全局只等待一项。仅匹配 DLC 8、对应的 `0x11…0x17`、电机 ID、`0x33`、RID 与发送后 24 ms 内接收的回包。不重试，不接受写应答。寄存器帧不会刷新物理失能证明。
- 新控制指令、停机、零点操作、身份失效、无法维持失能或 micro-ROS 会话重建都会作废快照。采集期间超过 1.2 秒未轮询或总计达到 6 秒会中止。完成结果最多保留 8 秒，已取完或客户端不再轮询后可被新快照替换。

每页的 `register_ids[24]` 顺序固定为 `4,5,6,7,8,9,11,12,13,14,20,21,22,23,24,25,26,27,28,31,32,33,34,36`。覆盖加减速、限幅、通信标识、版本、惯量、减速比、环路增益和滤波。`raw_values` 保存小端 CAN 原始字，7、8、9、13、14、36 是 uint32，其余按 IEEE-754 float32 位模式解释。ACC、DEC 及 Deta 保留驱动器给出的数值，不推定单位或固件支持程度。

`results` 逐项标记 `OK=1`、`TIMEOUT=2`、`TX_ERROR=3`、`NONFINITE=4`。只有 OK 可参与数值比较。超时和发送失败的字置零，非有限值保留原始位。正常读取的零值有效。单项失败会继续采集其余寄存器。

## 零点维护接口

GET/SET 的 `UInt32.data` 是关节位掩码；`0` 无效，`127` 表示全部关节。GET
读取 Damiao RID54 `x_off`（输出轴零点偏置，rad）。SET 发送 `0xFE`，把当前
输出轴位置设为零点；它不会执行独立的参数持久化命令。

SET 仅在全局 DISABLE、所选关节反馈有效、`|velocity| <= 0.10 rad/s` 且
`|effort| <= 0.50 Nm` 时执行。固件会再次发送 DISABLE，等待 20 ms，设置零点，
验证反馈位置在 ±0.05 rad 内，再读取 RID54。维护工作由电机任务异步执行，ROS
回调不直接进行阻塞式 CAN 操作。

`/stm32/zero_position/state` 的 `name` 与标准关节顺序一致，`position` 为 7 个
RID54 偏置，`header.frame_id="motor_zero_offset"`；velocity/effort 为空。
`/stm32/zero_position/status.data` 固定为：

```text
[sequence, operation, requested_mask, success_mask, failure_mask, result]
```

operation：`0=NONE`、`1=GET`、`2=SET`。result：`0=处理中/尚无结果`、`1=成功`、
`2=无效掩码`、`3=忙（保留）`、`4=未处于安全 DISABLE`、`5=反馈/运动状态不安全`、
`6=CAN/寄存器 I/O 失败`、`7=设零验证失败`、`8=电机桥尚未初始化`。并发维护
请求不会排队；当前请求完成前的新请求会被忽略。

joint1 操作示例：

```bash
# 读取零点
ros2 topic pub --once /stm32/zero_position/get std_msgs/msg/UInt32 '{data: 1}'
ros2 topic echo /stm32/zero_position/status --once
ros2 topic echo /stm32/zero_position/state --once

# 将当前位置设为零点（先支撑机械结构并确认 DISABLE）
ros2 topic pub --once /stm32/zero_position/set std_msgs/msg/UInt32 '{data: 1}'
```

## 修改与兼容性要求

修改 topic、消息字段、关节顺序、单位、QoS、频率、模式语义、限幅、超时、故障码
或维护命令时，必须在同一提交中更新本文档。自定义消息变化还必须重新构建
`libmicroros.a`，并确保 Jetson 工作空间安装完全相同的消息定义。

## micro-ROS Session 与诊断

活动 session 每 1 秒执行一次 Agent ping，传入的超时参数为 20 ms。单次失败不会销毁实体；
只有连续 3 次 ping 失败才重建 session。`rclc_executor_spin_some()` 的
`RCL_RET_TIMEOUT` 表示等待期内没有就绪数据，按正常结果处理；其他 executor 错误
也必须连续出现 3 次才触发重建。executor 取发布定时器、ping、校时中最近的剩余等待时间，上限 4 ms。常规 spin 后不再固定等待。
若同一 tick 连续四次立即返回且本轮有等待预算，至多等一个 tick，收到 USB 数据可立即唤醒。
首个活动 ping 与初次校时错开约 500 ms，正常间隔仍为 1 s。诊断首发目标为会话建立后约 250 ms，
与控制或零点状态同轮到期时最多让出一个正常发布周期，逾期优先补上。实际耗时还包括传输、回调及维护操作。该通信判定不改变 TRACK 100 ms 转 HOLD 和命令
丢失 500 ms 锁存 fault 11 的电机安全策略。

固件直接编译 `USB_DEVICE/App/microros_usb_transport.c`。可选 `MOTOR_TIMING_TRACE` 的[本地采集](./ros2-freertos-performance)不新增话题或诊断字段。USB CDC 使用异步传输。micro-ROS `write()` 将完整字节流复制到 RAM_D2 中的
16 KiB TX 环形队列后立即返回。写端发布分片后复查读指针，若读端已到达本段起点就立即通知。
有积压时后续分片共用已有唤醒，独立 `usbTx` 任务每批最多提交 512 字节给 CDC。
每次收到发送完成中断的信号量后才释放该段空间并复查队列。OTG HS IRQ 使用可调用
`FromISR` API 的优先级 5。RX 环形队列为 8 KiB，留一个空字节。ISR 整包入队后在空转非空时通知，无法容纳则整包拒收并计数。
Performance 在 RX 入队、RX 读出和 TX 入队中按连续内存段做块复制。42 B 和 64 B 是常见长度的优化分支，其他长度、环尾拆分和通知规则相同。
零超时空读直接返回，正超时复查队列并按剩余 RTOS tick 等待，接收令牌不能重新开始超时。
会话外开始发现前丢弃旧 RX 字节，活动会话中的 ping、校时不重置队列。发布周期为 4 ms（250 Hz 目标），
验收要求在 100 Hz JointCommand 输入下 Jetson 实收 JointState 持续高于 200 Hz。
旧阻塞式写入同时发布 JointState/HardwareStatus 时仅约 75 Hz，且会造成 RX overflow。

`/stm32/microros_diagnostics.data` v2 为 24 项，data[0]=2；原来的
1–15 项顺序和含义保持不变。旧 v1 为 16 项。索引 0–15 里的计数器从 STM32
启动后累计；索引 16–23 的语义见下方时钟诊断。完整顺序为：

```text
[schema_version, session_generation, last_exit_reason,
 last_spin_return_code, last_ping_return_code,
 consecutive_ping_failures, consecutive_spin_failures,
 spin_failure_count, ping_failure_count, publish_failure_count,
 usb_rx_overflow_count, usb_write_timeout_count,
 joint_state_publish_count, max_joint_state_publish_gap_ms,
 usb_tx_overflow_count, usb_tx_high_water_mark,
 clock_state, clock_sync_age_ms,
 clock_sync_success_count, clock_sync_failure_count,
 clock_sync_duration_ms, clock_sync_max_duration_ms,
 clock_epoch_generation, clock_correction_ms]
```

- `schema_version` 当前为 2。
- `session_generation` 每次成功创建完整 ROS 实体后加一；正常运行应保持不变。
- `last_exit_reason`：`0=NONE`、`1=连续 spin 错误`、`2=连续 ping 失败`、
  `3=实体初始化失败`。
- return code 保存最近一次底层 `rcl_ret_t`/`rmw_ret_t` 数值；
  `RCL_RET_TIMEOUT` 本身不增加错误计数。
- USB overflow/write timeout 或 session generation 持续增长，说明仍存在传输层或
  Agent 稳定性问题。可用相邻两次 `joint_state_publish_count` 之差核对实际发布率。
- `usb_tx_overflow_count` 表示 16 KiB TX 队列无法容纳完整 XRCE 写入的次数；正常为
  0。`usb_tx_high_water_mark` 是按写入前队深加本次长度计算的保守峰值，最多 16383 字节，环中预留一个空字节。
- `max_joint_state_publish_gap_ms` 是启动以来两次成功关节反馈发布之间的最大
  本地间隔；在上位机使用 100 ms timeout 时应始终显著小于 100。

诊断中 `joint_state_publish_count` 和 `max_joint_state_publish_gap_ms` 只统计板端实际选择的高频发布器。转换后的实收率和空档要在 Jetson 另测。

### 时钟诊断 v2 扩展

| 索引 | 含义 |
|---|---|
| 16 | clock_state：0 未同步、1 同步有效、2 同步过期 |
| 17 | 距最近有效同步的单调时间 ms；未同步（含 reset 之后）为 UINT32_MAX。过期（state 2）仍报告真实年龄 |
| 18 / 19 | 同步成功 / 失败累计次数（跨 session 累计，reset 不清零） |
| 20 / 21 | 最近 / 最大同步调用耗时 ms；拒绝的样本也计入，最大耗时只增不减 |
| 22 | clock_epoch_generation；成功建连与 session 退出时 reset 递增，当前无有效 stamp 或纠偏超过 100 ms 的新 epoch 也递增 |
| 23 | 最近接纳样本相对当前映射的纠偏 ms，以 int32 二补码装入 uint32；正值为时钟需前移 |

同步失效时，关节反馈（标准或紧凑）、HardwareStatus、MotorControlStatus 与零位状态
显式清零 stamp，避免残留上次值。诊断 1 Hz，关节/硬件目标频率仍为 250 Hz。

## POS_VEL V2 control and runtime configuration

`JointCommand` and `HardwareStatus` keep their existing ABI. V1 non-DISABLE
commands are MIT-only: they are admitted only when all seven modes have verified
MIT readback, no configuration is pending, and no V2 owner remains. V1 mode 3
is the global stop for either protocol; its sequence must be newer than the last
accepted V1 **or** V2 sequence (32-bit wrap comparison). Its control arrays are
ignored and cleared, so DISABLE remains available even with invalid stale gain
values or latched fault 11. DISABLE does not clear fault 11.

New endpoints (fixed-size arrays use the existing joint order):

| Endpoint | Type | QoS / cadence |
| --- | --- | --- |
| `/stm32/joint_commands_v2` | `microros_stm32h723_bridge/msg/JointCommandV2` | best effort, keep last, host-paced within the lease watchdog |
| `/stm32/motor_control_status` | `microros_stm32h723_bridge/msg/MotorControlStatus` | best effort, approximately 20 Hz (at least 50 ms between publications) |
| `/stm32/motor_control` | `microros_stm32h723_bridge/srv/MotorControl` | reliable service, nonblocking admission |
| `/stm32/read_motor_parameters` | `microros_stm32h723_bridge/srv/ReadMotorParameters` | reliable service, explicit read only, excluded on joint7 bench |

The versioned message/service definitions live in `interfaces/`. Before building
`libmicroros.a`, run `python3 scripts/prepare_microros_interfaces.py`; this overlays
the definitions into the initialized micro-ROS submodule and ensures at least
11 publishers, 6 subscriptions and 2 services without reducing larger local pools. Regenerate the static
library with the existing Docker command after an interface or pool change. Do not reuse
an older generated library. CI keys its cache on these versioned inputs.

### Admission and configuration

`boot_id` is two hardware RNG words sampled once per firmware boot. A clock/seed
error yields zero and disables V2 admission; MIT remains available. The RNG v3.2
conditioning reset follows [ST's HAL sequence](https://github.com/STMicroelectronics/stm32h7xx-hal-driver/blob/master/Src/stm32h7xx_hal_rng.c). Desktop JSON
must represent this 64-bit value and `source_id` as decimal strings. The Bridge
assigns each connection its `source_id` and incrementing nonzero `operation_id`.
Repeated identical service requests are idempotent; changing a request under the
same operation ID or replaying an older operation is rejected. A cached ACQUIRE
never recreates an expired lease.

1. Send a fresh V1 DISABLE and wait for status mode 3, no enabled axes, no lease
   and no pending operation. Firmware independently requires all seven drives'
   finite DISABLED feedback to be received strictly after its CAN DISABLE frames
   finish transmitting, with age at most 100 ms. `disabled_verified` publishes
   this proof: enqueueing stop frames, a zero enabled mask, and a newer status
   stamp alone do not prove a stop. A one-shot FDCAN1 TX FIFO empty event can
   wake the task during a runtime stop. On every wake or control deadline the
   task checks for all slots free and TXBRP zero. The next eligible control
   deadline requests feedback. RX timestamps originate in the
   FDCAN interrupt, so previously queued feedback cannot fabricate freshness. The local act of sending CAN DISABLE does **not** set the
   reported enabled mask to zero. Every explicit DISABLE sends stop to all seven
   drives even if the previous feedback still said disabled while enable was
   pending. A non-DISABLE accepted command invalidates the stop proof. ACQUIRE
   alone keeps `disabled_verified` true until its first motion frame.
   The FDCAN1 TX FIFO has eight slots, while seven unknown drive modes require
   fourteen STOP frames (both MIT and POS_VEL CAN IDs). A persistent pending
   bitmap drains only into currently available slots; FIFO saturation defers
   remaining frames without declaring a CAN fault or resending the completed
   prefix. Repeated DISABLE requests coalesce into the in-flight stop; new
   unknown-mode targets can only add to that set. Proof remains false until
   every required STOP has been queued, the hardware FIFO is empty, and all
   drives provide newer disabled feedback. A genuine enqueue error still reports
   fault 8 and preserves the unqueued targets for the next step. Startup waits
   outside a critical section for at most 100 ms for the initial STOP set to
   transmit before requesting any drive feedback/registers. Timeout leaves
   initialization incomplete and motion prohibited; runtime control steps can
   continue flushing STOP. Runtime flushing never sleeps or waits. Unexpected
   enabled feedback from an unselected axis stops the entire transaction through
   this same queue instead of issuing untracked individual STOP frames.
2. CONFIGURE (action 1) supplies the current boot/epoch, source, nonempty selected
   mask, desired control mode (MIT 1 or POS_VEL 2), and the exact latest accepted
   DISABLE sequence. It returns admission only. A stopped new source can take
   over an abandoned owner by CONFIGURE once no lease or switch is active.
3. The 4 ms control task enqueues at most one register request per step. POS_VEL
   configuration additionally requires fresh DISABLED feedback and selected-axis
   absolute speed at most 0.02 rad/s throughout the transaction. For each selected
   axis it first reads precise position RID `0x50`, requiring a finite value
   inside that axis's measured-position window (see the seven-axis tolerance below).
   This is the rotor-derived output position
   in radians, not the separate output-encoder RID `0x51`. It then writes
   register 10, waits for the matching write reply,
   settles for 20 ms, reads back, and checks the actual value. Matching requires
   feedback CAN ID, motor ID, register, transaction phase and ISR receive time
   at or after the request, with a reply age no greater than 100 ms. Write/read waits
   time out after 100 ms. No runtime register operation sleeps or waits in the
   control task. A write immediately marks that axis's actual mode unknown and
   unverified; only matching readback restores verification.
4. Observe matching `operation_id`, `OP_SUCCESS` and a new `control_epoch` before
   proceeding. Failure/cancellation also advances the epoch, leaves the drives
   disabled, revokes the lease, and reports a terminal state. Partial success is
   visible per axis; it must not be interpreted as a complete switch.
5. ACQUIRE (action 2) requires the same fresh disabled proof, verified POS_VEL on
   the selected supported axes and no faults. A new lease waits up to **2000 ms**
   from the MCU grant time for the first valid V2 frame. The control task and
   first-frame admission recheck the seven-axis disabled proof. Losing that
   proof revokes the unused lease. The wait never enables drives or sends
   targets. Invalid frames and duplicate requests cannot extend the deadline.
   At 2000 ms a valid frame is still admissible. After 2000 ms even a delayed
   ACQUIRE replay or command arriving before the next watchdog tick cannot
   revive the grant. Check the current `lease_id` in addition to the operation
   result. An expired idle grant clears the lease without fault 11.
   Older firmware uses a 500 ms first-frame window with the same protocol
   version. Hosts should be ready to stream as soon as they acquire a lease.
   After the first accepted frame (HOLD or TRACK), every subsequent frame must
   be accepted within **100 ms** of its predecessor. DISABLE still revokes the
   lease immediately. RELEASE (action 3) requires disabled proof and verified MIT on **all**
   axes; it clears ownership so legacy controllers can resume. CANCEL (action 4)
   revokes the lease, cancels configuration and requests DISABLE. Any V1 DISABLE
   also cancels an in-flight configuration. Fault 11 is never cleared by these
   actions; recovery still requires the existing reset procedure. Accepted ACQUIRE
   and RELEASE publish their own operation ID with SUCCESS immediately; CANCEL
   publishes its operation ID with CANCELLED. These do not advance the epoch
   unless they terminate an in-flight configuration.

### Motion, status and watchdogs

V2 supplies `boot_id`, `control_epoch`, `source_id`, `lease_id`, a shared monotonic
`sequence`, `control_mode=2`, `mode` HOLD 0 or TRACK 1, the exact acquired mask,
`position[7]`, and `velocity_limit[7]`. Unselected entries must be zero. All values
must be finite; selected speed limits must be positive and within the qualified
axis capability. TRACK targets must be inside its qualified position range.
HOLD position entries must be zero: these are placeholders, not movement targets;
its fresh measured position must be within the measured-position window below before admission
and again before latching the hold. There
are no MIT gains or effort fields. RETURN is rejected in V2.

Only selected axes are enabled, through their verified control mode CAN ID.
Unselected axes remain disabled. POS_VEL targets are emitted with the existing
8-byte float encoder at CAN ID `motor_id + 0x100`; receipt never changes a drive's
mode. After the first admitted V2 frame for a lease, firmware independently
reads RID `0x50` again while every drive is physically DISABLED and the selected
axes remain stationary (absolute speed at most 0.02 rad/s). The read is bound to
the current lease/epoch, must be finite and within the measured-position window below, and
must remain no older than 100 ms when enabling. A timeout, invalid reply,
cancellation or changed lease stops the transaction without a delayed enable.
The precise measured position is preloaded before a single FC enable frame;
the FC is not retried automatically. Both frames require two free CAN TX FIFO
slots; otherwise the task defers them together to a later cycle without waiting,
while the same seed-age, lease and STOP gates remain active. The explicit TRACK target is sent only
after all selected axes report enabled. Initial HOLD retains the precise seed
across repeated HOLD commands. Later HOLD transitions latch fresh feedback as
before. The requested positive speed limit is retained. These changes avoid an
initial target jump from quantized feedback; they do not qualify drive dynamics.
The periodic transport remains necessary: at >100 ms
without an accepted command, TRACK becomes HOLD and its lease is revoked; at
>500 ms fault 11 latches. As in V1, enabled drives remain in HOLD under fault 11
until explicit DISABLE; already disabled drives stay disabled. Feedback timeout,
drive error or CAN failure requests DISABLE and revokes V2 admission. Neither
late frames nor delayed ACQUIRE replies restart a revoked lease.

`MotorControlStatus` publishes actual per-axis modes, readback verification mask,
qualified support and limits, enabled mask from received feedback, current
`disabled_verified` proof, owner/lease,
configuration operation state, last accepted sequence, mode and fault. Rejected
V2 frames report `rejected_sequence` and `reject_code` without replacing the active
command or latching a hardware fault; a later accepted V2 frame clears the reject
code. V1 motion rejected during V2 ownership similarly reports MODE. Status may
retain an old rejected sequence when its code has cleared.

Service/status error codes: 0 NONE, 1 INVALID, 2 STALE_IDENTITY, 3 NOT_DISABLED,
4 BUSY, 5 UNSUPPORTED, 6 MODE, 7 LEASE, 8 SEQUENCE, 9 NONFINITE, 10 LIMITS,
11 FAULT, 12 READBACK, 13 TIMEOUT. Operation states: 0 IDLE, 1 PENDING,
2 SUCCESS, 3 FAILURE, 4 CANCELLED. Legacy fault codes retain their numbering;
code 13 CONTROL_MODE is reserved for V1 protocol mismatch, exposed as the V2
MODE rejection rather than interrupting the current owner.

### Qualification and verification boundary

`User/motor_capabilities.h` is deliberately unqualified: the reported POS_VEL
support mask is **0** and all POS limits are zero. DM4340P/DM4310 register mode,
reply format, positive speed-limit semantics, model/firmware range, HOLD, stop,
watchdog and recovery must be bench-qualified before enabling a table entry.
MIT integer encoding ranges are not used as POS_VEL capability claims. This
release implements the complete switching, admission and CAN path, exercised by
host simulation with a qualified mask; it does not claim hardware qualification.

The micro-ROS library is configured for 11 publishers / 6 subscriptions / 2 services / 1 client.
The production application uses 6 / 5 / 2 / 0. The opt-in joint7 bench build
has five extra publishers, one profile-request subscription and only the
motor-control service (11 / 6 / 1 / 0). Both use eight executor handles. Static messages avoid
per-frame allocations. Debug/Release cross-compilation and host tests do not prove
250 Hz timing, RTOS stack high-water marks, XRCE delivery or motor behavior on a
board; those remain bench checks before enabling POS support.

Local default image measurements at `72a1814` with GCC 9.3.1, including the
static RTOS heap reservation. See the [performance plan](./ros2-freertos-performance)
for the seven-axis and bench builds.

| Build | DTCMRAM / 128 KiB | RAM_D2 / 32 KiB | FLASH / 1 MiB |
| --- | --- | --- | --- |
| Debug | 123728 B (94.40%) | 26720 B (81.54%) | 183892 B |
| Release | 123720 B (94.39%) | 26720 B (81.54%) | 142688 B |

DTCMRAM headroom is limited; a successful link does not establish runtime stack
or heap headroom. Measure task stack high-water marks and allocator free/minimum
heap during Agent reconnect, active service requests and telemetry load before
hardware qualification. No firmware flash
or motor motion is required for the following tests:

```sh
cc -std=c11 -Wall -Wextra -Werror -IUser scripts/test_motor_control_v2.c User/motor_control_v2.c -o /tmp/motor-v2-test
/tmp/motor-v2-test
cc -std=c11 -Wall -Wextra -Werror -Iscripts/host_stubs -IUser scripts/test_motor_bridge_v2.c User/motor_control_v2.c User/damiao_protocol.c -lm -o /tmp/motor-bridge-v2-test
/tmp/motor-bridge-v2-test
cmake --preset Debug && cmake --build build/Debug
cmake --preset Release && cmake --build build/Release
```

### Explicit seven-axis URDF POS_VEL deployment profile

`MOTOR_POSVEL_URDF_PROFILE=ON` enables all seven capability bits (`0x7f`) in a
separate build directory. Default Debug, Release and Performance builds remain closed (`0`).
This is explicit operator configuration, **not completed model/firmware bench
qualification**. It is mutually exclusive with `MOTOR_BENCH_JOINT7_POSVEL` and
does not apply the temporary ACC profile or change drive parameters at startup.
MIT remains the startup mode; no lease, mode switch or enable is automatic.

The profile uses `rebotarm-ros2-stack` revision
`8e9b2381e415cf79b11d43e44b9788c3dc80c6c9`,
`src/rebotarm_gazebo/urdf/rebotarm.urdf` and
`src/plugin/microros_stm32h723_bridge/urdf/rebotarm.arm.micro_ros.xacro`.
Firmware does not load a live URDF: changes to limits, zero or calibration require
reviewing and rebuilding this configuration.

| Axis | Model family | Raw motor position (rad) | Command speed cap (rad/s) |
| --- | --- | --- | --- |
| joint1 | DM4340P | -2.8 .. 2.8 | 1.0 |
| joint2 | DM4340P | -3.14 .. 0 | 1.0 |
| joint3 | DM4340P | -3.14 .. 0 | 1.0 |
| joint4 | DM4310 | -1.87 .. 1.57 | 1.0 |
| joint5 | DM4310 | -1.57 .. 1.57 | 1.0 |
| joint6 | DM4310 | -3.14 .. 3.14 | 1.0 |
| joint7 / left finger | DM4310 | -7.8043180 .. 0.4972534 | 1.0 |

The configured command ceiling is **1.0 rad/s inclusive** on all seven axes.
Bridge and desktop admission use the firmware-advertised cap; this does not
change an existing form draft or automatically command maximum speed. Values
above 1.0, nonpositive or nonfinite remain rejected. The separate joint7 bench
profile retains its own 0.1 rad/s maximum and feedback stop settings.

Joint7 URDF is prismatic, **0 .. 0.0715 metres**, not radians.
`finger_m = raw_rad * -0.008612826752 + 0.004282757541`; firmware endpoints are
rounded inward at float precision. TRACK targets must stay inside these nominal
bounds: for example a joint7 target of `0.511749 rad` is still rejected.

The seven-axis profile allows **0.1 rad inclusive beyond each nominal endpoint
for measured positions only**. The same window is used for mode-entry RID `0x50`,
precise enable seeding, HOLD admission/latching and runtime feedback checks.
Joint7 tolerance is in raw motor radians (0.1 rad is approximately 0.8613 mm of
single-finger travel), not metres. For example measured joint3 `0.001335 rad`
and joint7 `0.505264 rad` pass this window. A finite reading outside
`[position_min - 0.1f, position_max + 0.1f]` is rejected; mode entry reports
LIMITS (10), and active control latches COMMAND_LIMIT and requests DISABLE.
Nonfinite readings and invalid bounds remain rejected. Default and joint7 bench
profiles retain strict measured bounds with no added tolerance.

The precise seed and HOLD position retain the actual measurement, including
when it is slightly outside nominal bounds; they are never clamped to an endpoint
(which would cause movement on enable). Explicit TRACK targets retain the nominal
bounds and speed caps advertised in capabilities. No automatic motion or re-zero
is performed to get into range. URDF limits alone do not prove the installed
mechanism is safe across the full stroke.

Existing identity, ownership, lease, explicit DISABLE, fresh feedback, mode
readback, positive finite speed, fault and watchdog gates remain. The profile
checks selected axes' measured position on every active V2 control step.
Unselected/disabled axes are not commanded to move into their limits. Position
bounds and command speed caps are not independent force or torque protection.
Previously observed joint7 overshoot remains a hardware validation limitation;
full-stroke and six-arm-axis behavior have not been qualified by host tests.

```bash
./scripts/flash.sh --posvel-seven --build-only
# After checking MCU/probe identity and supported, output-off hardware:
./scripts/flash.sh --posvel-seven --serial VERIFIED_STLINK_SERIAL
cmake --preset Release -B build/PosVelSevenRelease -DMOTOR_POSVEL_URDF_PROFILE=ON
cmake --build build/PosVelSevenRelease
python3 scripts/test_posvel_profile.py
```

The seven-axis flash helper requires an explicit probe serial and uses
`build/PosVelSevenDebug` or, with `--performance`, `build/PosVelSevenPerformance`.
The speed preset alone grants no POS_VEL capability. Flashing
resets the MCU at `0x08000000`. Read back a new boot ID, mask, per-axis limits,
MIT modes and all-axis disabled feedback before using the application.
The application must honor capability/feedback gates; do not bypass them to
make the POS_VEL button clickable.

### Joint7 bench image

`MOTOR_BENCH_JOINT7_POSVEL` defaults OFF. Production builds still report no
qualified POS_VEL axes. The opt-in image provides a way to collect the first
hardware evidence without labeling a model qualified: it can expose **only
joint7 (mask 0x40, CAN ID 7, feedback ID 0x17, DM4310)**. All other POS entries
are cleared. Existing DISABLE proof, mode readback, ownership, finite command,
position/speed admission and watchdog gates remain in force.

Build configuration requires explicit finite decimal `MOTOR_BENCH_POSITION_MIN`,
`MOTOR_BENCH_POSITION_MAX` and `MOTOR_BENCH_VELOCITY_MAX`, with min < max and
0 < speed <= 0.1 rad/s. The window must lie inside the feedback encoding range
[-12.5, 12.5], which is **not a physical travel limit**. Use a dedicated build
directory. Configuring the bench option in production Debug, Release or Performance directories
is rejected. There are no motion defaults or automatic enables.

At startup, after MIT initialization and before command admission, the bench
image requires disabled feedback from every drive and reads only joint7 RIDs:

| Diagnostic index | RID | Meaning / representation |
| --- | --- | --- |
| 0–3 | 13, 14, 15, 36 | hardware version, software version, serial, sub-version; uint32 |
| 4–7 | 11, 4, 5, 6 | Damp, ACC, DEC, MAX_SPD; float bits |
| 8–10 | 21, 22, 23 | PMAX, VMAX, TMAX; float bits |
| 11 | 31 | Deta, speed-loop damping factor; float bits |

Each read has a 100 ms deadline and must match feedback CAN ID, motor ID, read
marker and RID. No parameter writes or persistence commands are issued by this
diagnostic. Any read failure, nonfinite or nonpositive ACC/MAX_SPD, nonfinite or
nonnegative DEC, Deta outside the finite range [1, 30], unexpected feedback
scaling (must be 12.5/30/10), or startup position outside the supplied window
leaves support mask 0. The temporary-profile bench additionally requires the
exact startup ACC/DEC baseline bits `0x40000000 / 0xc0000000` (2 / -2).
An MCU reset does not power-cycle the drive: a leftover volatile profile must
not become a newly accepted baseline. Damp is the physical viscous coefficient, **not** the
speed-loop damping factor: its existing finite-positive check is retained as
an additional conservative data check, and never substitutes for reading Deta.
MAX_SPD describes the motor before the gearbox; it is not compared directly
with the output-shaft POS_VEL command cap. The explicit command cap still
remains at or below 0.1 rad/s. These basic parameter checks do not qualify the
inner-loop tuning or establish torque limits.
The additional startup delay can be up to 1.2 seconds. Runtime switching stays
asynchronous. Normal fresh physical DISABLE proof is still required afterwards.

`motor_bench_diagnostics` is a volatile global ELF symbol available to a debugger:
magic `0x4a374233` (J7B3), complete, read_mask (`0xfff` when every read succeeded),
admitted_mask, configured bounds, startup_position, raw[12], and errors[12].
The layout is 148 bytes, little-endian Python format `<4I4f12I12i2I3f`:
raw starts at byte 32, errors at 80, trip_reason at 128, trip_ms at 132,
and trip_position/velocity/effort at 136/140/144. It differs from the previous
140-byte J7B2 layout; never decode one with the other's offsets.
Use `arm-none-eabi-nm` to locate it and read it through SWD only while the arm is
disabled; halting an actively controlled MCU would interrupt its command stream.
Decode an already captured dump with
`python3 scripts/decode_joint7_bench.py /path/to/joint7-diagnostics.bin`.
The decoder rejects other lengths/magic and never accesses hardware.
`complete=1` and `admitted_mask=0x40` mean bench prerequisites passed, **not** model
qualification. Record the actual version/parameter values with test evidence.

During a joint7 V2 motion session only, the bench image also stops on actual
feedback outside the configured position window without a tolerance expansion,
absolute velocity above 0.1 rad/s, absolute reported effort above 0.30 N·m,
nonfinite feedback, or feedback age over 100 ms (CAN RX timestamp). The control
and safety paths use the existing lease revocation and all-axis DISABLE, clear
POS support, and latch `trip_reason`, `trip_ms`, `trip_position`, `trip_velocity`
and `trip_effort` in the diagnostics. Reasons are 1 stale/invalid, 2 nonfinite,
3 position, 4 speed, 5 effort. All subsequent motion commands are rejected;
explicit DISABLE remains available and does not erase the diagnostic. Nothing
automatically resets the MCU or restarts motion. Investigate the cause before
an explicit restart/reflash. This is a feedback-triggered stop; it cannot impose
a drive-internal current/torque ceiling or guarantee zero transient overshoot.
`MOTOR_BENCH_OVERSPEED_STOP` defaults to `ON`. An explicitly supervised
joint7 bench build may set it to `OFF` (flash script: `--disable-overspeed-stop`
with `--bench-joint7`). This suppresses only speed trip reason 4: speed remains
measured and captured; nonfinite feedback, position, effort, freshness, lease
and DISABLE protections remain active. Production builds reject this opt-out.
The flash script explicitly restores `ON` when the flag is absent, so a prior
supervised build does not silently carry the opt-out into the next invocation.
The option does not change command speed or qualify POS_VEL operation; record
the build flag in the test receipt. Existing snapshot fields do not expose it.

`MOTOR_BENCH_EFFORT_STOP` independently defaults to `ON`. A supervised bench
may explicitly set it to `OFF` (`--disable-effort-stop`) to record reported
effort without triggering reason 5 above 0.30 Nm. It may be combined with the
speed-stop opt-out. No drive-native current/torque/protection registers are
modified by either build option. Nonfinite values, position window, feedback
freshness, lease and DISABLE protections remain. Production configurations
reject either opt-out. The script restores both options to `ON` unless each
flag is explicitly provided. Record both flags with the captured evidence;
existing snapshot fields do not encode these switches.

The 0.1 rad/s feedback stop threshold is separate from the command speed cap
(`MOTOR_BENCH_VELOCITY_MAX`, at most 0.1 rad/s); configuring the cap does not
increase the requested speed. Existing 0.05 rad/s configurations remain valid.
A supervised trial may explicitly configure and command 0.1 rad/s; slower
0.005 rad/s trials remain supported. The independent feedback stop remains
0.1 rad/s by default, so feedback overshoot can still stop a command at the
ceiling unless the separate supervised opt-out is explicitly selected.
This bench-only ceiling is not production motor qualification.

With the bench diagnostics, profile transaction, guard and queued STOP
bookkeeping, local linked DTCMRAM use at `72a1814` is 125392 bytes (Debug) / 125376 bytes
(Release), about 95.7% of 128 KiB. This remains a static
link measurement; task stack high-water marks and allocator headroom still need
hardware measurement under the intended traffic.

Example **build only**, using an explicitly reviewed local window (never infer
that these numbers suit a different robot or current position):

```bash
./scripts/flash.sh --bench-joint7 --position-min 0.48 --position-max 0.51 \
  --velocity-max 0.05 --build-only
cmake --preset Release -B build/BenchJoint7Release \
  -DMOTOR_BENCH_JOINT7_POSVEL=ON -DMOTOR_BENCH_POSITION_MIN=0.48 \
  -DMOTOR_BENCH_POSITION_MAX=0.51 -DMOTOR_BENCH_VELOCITY_MAX=0.05
cmake --build build/BenchJoint7Release
```

Only after reviewing current feedback, travel direction, mechanical clearance,
probe/MCU/address and on-site safety confirmation, repeat the flash script with
the same bounds and `--serial <verified-probe>` instead of `--build-only`.
The repository's existing gripper calibration records raw closed 0.497253418 and
open -5.308041573 rad. A raw position greater than the closed endpoint must not
receive a positive trial step; first move only toward the negative/open
direction and do not automatically return into the closed stop. The example
window is a transient bench envelope, not a replacement for that calibration.

Suggested evidence sequence: fresh DISABLE; apply the bounded volatile profile
and verify its independent readbacks; CONFIGURE joint7 and verify mode readback;
ACQUIRE; stream initial precise-position HOLD at 20 Hz; a small reviewed opening step;
HOLD; explicit DISABLE and physical disabled proof; restore MIT and RELEASE;
restore the original acceleration and independently verify ACC and DEC.
Monitor actual position, velocity, effort, feedback age, other-axis enabled bits
and faults throughout; stop on any breach of the agreed test envelope. POS_VEL
does not expose a commanded torque cap. Record HOLD/stop/recovery/watchdog and
RTOS/XRCE measurements before considering any production qualification entry.

The [manufacturer DM4310 manual](https://docs.openarm.dev/assets/files/dm4310-5d089e0b013d8e2fc203c5b670008a66.pdf),
pages 5–7, defines position in rad, the maximum absolute speed in rad/s, and
little-endian float commands at motor ID + 0x100; it also requires positive
internal damping. The manufacturer's [DM-J4310-2EC V1.1 manual V1.3 (2026-09-14)](https://github.com/dmBots/DM-J4310-2EC/blob/master/manual/DM-J4310-2EC%20V1.1%20%E5%87%8F%E9%80%9F%E7%94%B5%E6%9C%BA%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6%20V1.3%202026-09-14.pdf),
pages 18–19, specifies negative DEC, physical Damp at RID 11, and speed-loop
Deta at RID 31 with an allowed range [1, 30]. The [manufacturer's common drive
protocol V1.4](https://gitee.com/kit-miao/damiao-document/blob/master/%E8%B0%83%E8%AF%95%E5%8A%A9%E6%89%8B%E4%BD%BF%E7%94%A8%E8%AF%B4%E6%98%8E%E4%B9%A6%EF%BC%88%E8%BE%BE%E5%A6%99%E9%A9%B1%E5%8A%A8%E6%8E%A7%E5%88%B6%E5%8D%8F%E8%AE%AE%EF%BC%89V1.4.pdf),
pages 39–40, distinguishes physical viscosity from the speed-loop damping
factor and describes MAX_SPD before the gearbox. Its suggested damping range
2.5–20 (default 4) is tuning guidance, distinct from the register's allowed
range. The bench readout independently checks Deta, without substituting Damp
or MIT's application Kd. Verify the actual motor revision against the manual.


### Bench volatile acceleration profile

This interface exists only in the explicitly enabled joint7 bench image. It
does not qualify a motor model or change the production support mask. The fixed
profile 1 writes **only RID 4 ACC** on motor 7, using volatile CAN marker `0x55`:
`2.0` (`0x40000000`) → `0.0002` (`0x3951b717`). RID 5 DEC must remain `-2.0`
(`0xc0000000`) and is independently read before and after every transaction;
it is never written. Keeping DEC preserves the existing deceleration setting.
There is no arbitrary RID/value argument, `0xAA` save, zero-offset change, fault
clear, motor enable, automatic retry with a new operation, or MCU reset.

The motor task executes a nonblocking state machine. Fresh baseline reads
precede the first write; a successful write acknowledgement alone is insufficient.
After a 20 ms settling interval it independently reads both ACC and DEC. A
missing write acknowledgement still requires independent readback. Failures
after a potentially effective write initiate one bounded rollback. A failed
rollback leaves `RESTORE_REQUIRED` and inhibits movement. The exact originals
are retained for the entire boot and are never overwritten by a later request.
Only one successfully prepared APPLY is allowed per boot. An explicit RESTORE
can retry recovery, but cannot choose a different value.

APPLY requires initialization, fresh verified all-axis DISABLE, no owner,
lease, switch, fault or zero maintenance, and matching boot, control epoch,
DISABLE sequence and profile generation. RESTORE retains all output-off gates
but may run with a latched fault or retained owner: it only restores the saved
same-boot ACC bits, without clearing the fault, changing owner/mode or enabling
output. Busy or uncertain recovery blocks non-DISABLE commands, mode/lease
mutations and zero maintenance. STOP remains available and cancels an in-flight
APPLY; repeated STOP cannot restart an already-running recovery deadline.
POS_VEL ACQUIRE and non-DISABLE V2 commands additionally require the profile's
verified APPLIED state. Restoring parameters therefore closes this motion gate.

Both Topics use `std_msgs/msg/UInt32MultiArray`, empty `layout.dim`, zero
`layout.data_offset`, BEST_EFFORT and VOLATILE QoS:

- `/stm32/joint7_bench_profile/request`: fixed 14 words; no message is sent by
  default. Identical retries are idempotent, conflicting operation IDs rejected.
- `/stm32/joint7_bench_profile/status`: fixed 32 words, at most 20 Hz, only after
  verified all-axis output-off with no switch/lease. Status is suppressed during
  motion and the stop-proof interval, just like the diagnostic Topics.

Request words (all uint32, uint64 IDs split low then high):

| Index | Meaning |
| --- | --- |
| 0–2 | magic `0x4a375131` (J7Q1), version 1, length 14 |
| 3–6 | boot low/high, source low/high |
| 7–9 | nonzero increasing operation ID, action APPLY=1 / RESTORE=2, profile=1 |
| 10–12 | expected control epoch, latest DISABLE sequence, expected profile generation |
| 13 | valid-until MCU tick, 1–1000 ms in the future at admission; wrap-aware |

Status words:

| Index | Meaning |
| --- | --- |
| 0–5 | magic `0x4a375031` (J7P1), version 1, length 32, boot low/high, MCU tick |
| 6–9 | phase, result, error, profile generation |
| 10–14 | source low/high, operation ID, action, profile ID |
| 15–17 | busy, possibly modified (`dirty`), original values recorded |
| 18–21 | original ACC/DEC bits, latest independently read ACC/DEC bits |
| 22–24 | latest read mask (ACC bit 0, DEC bit 1), applied verified, restore verified |
| 25–27 | operation start, phase start, completion MCU ticks |
| 28–31 | last rejected operation/error, cumulative write attempts, rollback attempts |

Results are IDLE=0, PENDING=1, APPLIED=2, RESTORED=3, ROLLED_BACK=4,
FAILED=5, RESTORE_REQUIRED=6. Errors are OK=0, INVALID=1, IDENTITY=2,
STALE=3, BUSY=4, UNSAFE=5, BASELINE=6, CAN=7, TIMEOUT=8, READBACK=9,
NO_ORIGINAL=10, CANCELLED=11. Phases 0–11 are IDLE, READ_ACC, WAIT_ACC,
READ_DEC, WAIT_DEC, WRITE_ACC, WAIT_WRITE, SETTLE, VERIFY_ACC,
WAIT_VERIFY_ACC, VERIFY_DEC, WAIT_VERIFY_DEC. Each CAN phase has a 100 ms
deadline; the operation is bounded to 1200 ms and rollback to 600 ms, including
FIFO backpressure or waiting for output-off proof. Replies must match feedback
CAN ID `0x17`, motor 7, marker, RID, phase and a nonfuture receive timestamp
at or after the phase's send time.

Run `python3 scripts/joint7_bench_profile.py --boot <reviewed-boot-id>` in the
ROS overlay for read-only observation (no publisher). Explicit `--action apply`
or `--action restore` sends only the fixed profile request; neither sends a
motion command. Redirect JSONL stdout to a new evidence file **before APPLY**:
the helper flushes baseline/identity evidence before publishing and verifies
terminal independent readbacks. It also checks that each profile endpoint is
the single expected MCU node. Its three identical request transmissions are
one operation, not new automatic attempts. An uncertain result requires output
to remain off until current state and recovery evidence are reviewed.

**A drive may retain volatile ACC across MCU restart or reflash.** Persist the
original bits and drive/MCU identity before APPLY. New startup admission rejects
nonbaseline ACC/DEC and never writes them back automatically. Same-boot RESTORE
records cannot survive MCU reset, and an old-boot request is rejected. Never
use a restart as evidence of restored parameters. Neither parameter readback
nor a sampled speed guard guarantees continuous physical speed or arrival.

### Bench diagnostics over ROS

The explicitly enabled joint7 bench image also publishes four `std_msgs/msg/UInt32MultiArray`
Topics with BEST_EFFORT / VOLATILE QoS. They are absent from production builds:

- `/stm32/joint7_bench_snapshot`: at most 1 Hz; original J7B3 admission/trip
  diagnostics, an additional startup-only register observation, trace metadata,
  current/minimum FreeRTOS free heap bytes, micro-ROS task minimum unused
  stack words, and the cumulative FDCAN1 RX queue overflow counter. These counters do not measure every control/safety task's stack.
- `/stm32/joint7_bench_trace`: at most 20 Hz, up to eight records per page;
  repeatedly exports the frozen retained window so a late subscriber can collect
  all pages. Transport delivery is not guaranteed; the offline decoder detects
  missing/conflicting pages rather than assuming completeness.
- `/stm32/joint7_bench_calibration`: at most 1 Hz; a separate startup-only
  observation of drive timeout, inertia and electrical identification values.
  It does not change the original snapshot/trace or profile message layouts.
- `/stm32/joint7_bench_startup_trace`: independent first-enable prefix (J7E1),
  up to eight records per page, exported repeatedly after freezing. The two
  trace Topics share a total limit of 20 pages/s; when both are frozen each
  receives 10 pages/s. A subscriber must collect both independently.

Publishing occurs only in the micro-ROS task, after fresh verified all-axis
DISABLE, with no enabled axis, no switching and no lease. All four Topics are
suppressed during motion and the stop-proof interval. The real-time paths only
copy bounded records; they never allocate, serialize, wait for ROS, or publish.
Message backing arrays are static. A page copy holds the existing critical
section for at most eight records (128 bytes). Readout cannot clear faults,
change qualification, acquire a lease, send a command or restart a capture.

After the existing twelve admission reads, startup observes joint7 RIDs
`20,24,25,26,27,28,32,33,34` (Gr, I_BW, KP_ASR, KI_ASR, KP_APR, KI_APR,
V_BW, IQ_c1, VL_c1). Each is a float32 bit pattern with an independent signed
read result; the separate read mask and completion flag distinguish a successful
zero from a missing value. Each read has the same 100 ms bound; these extra reads
can add up to 0.9 s. They run only when startup feedback reports all drives
DISABLED. Their success or numerical value does **not** change the original
admission criteria or establish dynamic qualification. These diagnostic Topics
issue no register write or save operation. The separate explicit profile
transaction below is the only added acceleration writer.
The original 148-byte J7B3 SWD layout is unchanged.

Interpret parameters against the actual drive revision. The cited DM-J4310-2EC
V1.1 manual V1.3, page 26, describes ACC/DEC as rotor-side **Krad/s²** in non-MIT
modes. If that revision applies, nominal output acceleration is
`1000 * ACC / Gr` (DEC is negative), not simply ACC in output rad/s². This is a
parameter interpretation, not a measured acceleration guarantee. The same page
labels the damping factor unused, unlike older general tuning guidance. A
successful Deta read therefore does not prove that the running firmware uses it
to limit overshoot. Record raw software/sub-version and loop values; never
change Gr or assume that register validity qualifies low-speed POS_VEL.

The calibration observation reads the following fixed joint7 RIDs after the
existing loop reads. Each has an independent 100 ms deadline; the additional
startup delay is bounded by 0.8 seconds. Reads are skipped if initial feedback
did not establish that all axes were disabled. No value or read success affects
admission, the POS_VEL support mask, profile values, faults or automatic enables.
No write, save or recalibration is performed.

| Index | RID | Value | Representation |
| --- | --- | --- | --- |
| 0 | 9 | TIMEOUT, in 50 µs units | uint32 |
| 1 | 12 | Inertia | float32 bits |
| 2 | 16 | NPP, pole pairs | uint32 |
| 3–5 | 17, 18, 19 | Rs, Ls, Flux | float32 bits |
| 6–7 | 1, 30 | KT_Value, GREF | float32 bits |

The separate J7C1 wire message is 29 uint32 words, empty layout and zero offset:
words 0–6 use the common magic/version/length/boot low/boot high/MCU tick/reserved
header, with magic `0x4a374331` and version 1. Word 7 is reserved zero.
Words 8–12 contain observation version 1, completion, read mask, start tick and
completion tick; 13–20 are the eight raw register words; 21–28 are signed int32
read errors represented as uint32. `complete=1` means collection ended, even
when reads failed. Never interpret zero-filled unread data as a successful zero.
Nonfinite float bits remain explicitly invalid observations. Existing J7S1,
J7T1, J7B3 and J7P1 layouts and historical captures remain supported.

These values support a read-only comparison with the motor's own factory record.
The [B601-DM default export](https://files.seeedstudio.com/wiki/robotics/projects/rebot_arm/DM4310_Default_Parameters.txt)
is an example for motor ID 4, not a joint7 image to import. Matching software
and sub-version is useful context, but reserved hardware/SN fields and a
different identified inertia or damping value cannot establish a damaged motor
or justify overwriting its individual calibration. The diagnostic supplies no
automatic restore, tuning or qualification decision.

The 512-record ring occupies 8192 explicitly initialized NOLOAD bytes in RAM_D1,
outside DTCMRAM and the RTOS heap. Local default Debug/Release builds at `72a1814` use
123728/123720 DTCMRAM bytes with no trace allocation. The diagnostic bench
Debug/Release images, including the profile transaction, calibration readout and independent first-enable prefix,
use 125392/125376 DTCMRAM bytes (about 95.7%), 12288 RAM_D1
bytes, and 26720 RAM_D2 bytes. These link sizes include static reservations;
read the runtime counters as well before drawing conclusions about headroom.
Records contain MCU milliseconds, a tag and the
exact eight payload bytes. TX records identify the HAL enqueue result only:
**TX_OK is not a wire-level TX-complete event or an execution acknowledgement**.
No FDCAN FIFO/interrupt configuration is changed. RX records retain the existing
ISR receive timestamp but are recorded when consumed by a task; records across
TX/RX may consequently appear with non-monotonic timestamp order. A missing
frame before the consumer cannot be reconstructed by this trace. Compare the RX
queue overflow counter before/after a trial; it is distinct from ring overwrite
and does not count other possible hardware or transport losses.

Only joint7 CAN frames are recorded (motor IDs 7 / 0x107, addressed register
requests on 0x7ff, and feedback 0x17), together with accepted V2, STOP and TRIP
markers. The ring arms after the first accepted joint7 V2 command. Startup,
preflight and configuration DISABLEs do not freeze it. The first subsequent
active-to-DISABLE or bench trip triggers at most 100 ms or 32 additional records
of tail capture, whichever occurs first, then freezes. Repeated DISABLE, ROS
reconnect and later commands do not clear or reopen this first capture. This is
one capture per boot; retain it before any independently justified restart.
Overwritten records and stale/future page cursors are explicitly reported.

The independent 256-record first-enable buffer adds 4096 NOLOAD bytes in RAM_D1.
It arms immediately before the first lease's pre-enable `0x50` request, inserting
a START marker (kind 7), so idle/configuration traffic cannot consume its space.
It never overwrites records and cannot rearm until boot. It freezes 100 ms after
FC is successfully enqueued, or earlier on capacity, STOP or TRIP; without FC
it freezes after 500 ms. Freeze reasons are 0 none, 1 enable window ended,
2 capacity, 3 no-enable timeout, 4 STOP, 5 TRIP. Freezing alone does not prove
that a complete or successful enable sequence was recorded. Check START,
matched `0x50` request/reply, identical precise target preload, FC and the first
enabled feedback in order, plus page completeness. The original rolling buffer
continues to retain the stop tail independently.

J7E1 (`0x4a374531`) uses the same common words 0–6 and unchanged record tags.
Words 7–15 are metadata version, armed, frozen, freeze reason, total count,
start MCU ms, FC enqueued, FC MCU ms, and first command sequence.
Words 16–21 are page start, page count (0–8), gap flag, capacity=256,
record words=4, and reserved=0. Records begin at word 22; total length is
`22 + 4 * page_count`. Unarmed/unfrozen prefixes are not published. The START
marker contains command sequence in data0 and zero in data1. J7S1, J7T1,
J7C1, J7B3 and J7P1 layouts are unchanged.

`UInt32MultiArray.layout` is empty. `data` contains numeric uint32 words; all
float32 and signed-error values are carried as their raw bits. The v1 layouts are:

| Message | Word indices | Meaning |
| --- | --- | --- |
| Both | 0–6 | magic (`J7S1`=0x4a375331 or `J7T1`=0x4a375431), version=1, total word count, boot low/high, current MCU ms, reserved=0 |
| Snapshot | 7–9 | free heap bytes, minimum ever free heap bytes, micro-ROS stack high-water words |
| Snapshot | 10–15 | section lengths 37/23/11, cumulative FDCAN1 RX queue overflow, then two reserved zero words |
| Snapshot | 16–52 | unchanged J7B3 admission/trip data, 37 words |
| Snapshot | 53–75 | loop version, complete, read mask, start/end MCU ms, raw[9], signed errors[9] |
| Snapshot | 76–86 | trace metadata, 11 words |
| Trace | 7–17 | trace metadata, 11 words |
| Trace | 18–23 | first page sequence, count (0–8), gap flag, ring capacity=512, record words=4, reserved=0 |
| Trace | 24 onward | count records of `[MCU ms, tag, data0, data1]` |

Trace metadata order is version, retained first sequence, next sequence, count,
overwritten, armed, triggered, frozen, trigger kind, trigger MCU ms, tail count.
Sequence arithmetic is unsigned modulo 2³². Tags encode CAN ID in bits 0–10,
DLC in 11–14, axis in 15–17 (7), kind in 18–21, and zero in all higher bits.
Kinds 1/2/3 are TX enqueue OK/error/RX; kinds 4/5/6 are accepted V2/STOP/TRIP.
CAN bytes are packed little-endian in data0/data1. Markers contain sequence in
data0 and mode|control_mode<<8|mask<<16, fault, or trip reason in data1.

The offline decoder `scripts/decode_joint7_bench_ros.py` reads saved JSON/JSONL;
it does not open ROS, serial or network connections. Keep original ROS messages
alongside the decoded report. A complete retained trace still cannot prove
unobserved peaks, missing ISR frames, actual wire transmission or safe motion.


## 协议版本 3：驱动故障恢复

`MotorControlStatus.protocol_version=3` 表示在现有 V2 序列化布局上支持 `MotorControl.action=5`（RECOVER）。消息字段和服务字段不变；调用方使用 action 数值 5，先升级 Bridge/桌面再升级固件。版本 2 不支持此动作。其余配置、许可及控制帧语义不变。

恢复请求必须带当前 boot_id/expected_control_epoch、非零 source_id/operation_id、非零七轴 active_joint_mask、最新 DISABLE sequence；control_mode 与 lease_id 均为 0。只允许恢复 DRIVE（7），拒绝通信丢失锁存、台架故障、维护忙和其他故障。请求方必须先确认支撑、排除阻碍及冷却。固件独立验证实际 STOP 已完成、七轴 STOP 后新鲜反馈、速度绝对值不超过 0.05 rad/s、已知驱动模式；未选轴必须失能，所选轴只允许失能或驱动故障码 8..E。

控制循环按实际驱动模式的 CAN ID 向选中轴发送一次 `FF FF FF FF FF FF FF FB`（清错误），例如 joint3 MIT=0x003、POS_VEL=0x103。队列拥塞时非阻塞等待，发送失败立即失败。FIFO 排空后必须收到七轴更新的反馈，全部为失能、无驱动错误且稳定 200 ms；2 s 总超时。成功才清除 DRIVE 锁存，operation_state=SUCCESS、error_code=0、control_epoch 增加、owner/lease/selected mask 清零。反馈丢失、错误未消除、使能/运动或其他故障使事务失败，保持失能并请求 STOP。

DISABLE、普通命令及零位维护结果不能清除此驱动故障锁存。显式 DISABLE 取消进行中的恢复；同 operation 重放只返回缓存受理结果，不再次清错。恢复不执行 FC 使能、FE 设置零位、驱动模式修改或运动目标，恢复成功不恢复之前的控制会话。状态码 0xC 为线圈过温；清错成功只证明当前读回正常，不证明机械阻碍或发热原因已根治。

## MIT 掩码协议 v4

新增 `/stm32/joint_commands_masked`，类型 `microros_stm32h723_bridge/msg/JointCommandMasked`。旧 `JointCommand` 消息布局和 `/stm32/joint_commands` 整组控制语义保持不变。新消息在 mode 后增加 `uint32 active_joint_mask`，bit 0–6 选择 joint1–joint7，其余字段与旧 MIT 相同。非 DISABLE 掩码必须是编译可用轴的非空子集；未选中轴的五个控制字段必须全部为零。

仅选中轴会接收 FC 使能和 MIT 控制帧。零目标位置合法，不从位置或增益推断选择。超时 HOLD 保留掩码；超过通信丢失锁存时间后拒绝新运动，保持既有通信保护策略。掩码或旧/新 Topic 变更要求先显式 DISABLE 并以新鲜反馈证实输出关闭，旧整组发布者不能接管正在运行的掩码控制。未选中轴意外使能、驱动故障、反馈超时等现有保护仍有效。DISABLE 始终为全局停止，控制字段清零，sequence 继续校验。

`MotorControlStatus.protocol_version=4` 宣告支持，状态线格式不变；MIT 运行/HOLD 中 selected_joint_mask 返回已接受掩码。需要同时部署 ROS 接口包、Bridge 和固件；旧版本不能通过将未选中通道清零来实现安全单轴 MIT。所有轴实际驱动模式仍须读回 MIT 才接受 MIT 指令。

micro-ROS 生成脚本保证至少 6 个 subscription（含可选 bench）和 11 个 publisher。新增接口后必须重新生成 libmicroros.a 与头文件，不能仅复制消息头。
