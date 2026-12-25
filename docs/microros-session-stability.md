# micro-ROS Session 稳定性验证

## 故障链与修复

故障最初表现为 ros2_control 启动约 1 秒后 JointState 超时，Agent 同时出现
`delete_client/create_client`。固件诊断确认：旧阻塞式 USB CDC 在 200 Hz 状态
发布目标下实际约为 75 Hz；叠加 100 Hz JointCommand 后，USB RX 环形缓冲
溢出，ping 回包丢失，旧逻辑随即销毁并重建 XRCE session。fault 11 是上位机停止
命令后触发的安全锁存结果，不是首因。

修复内容：

- USB CDC 使用 16 KiB TX 队列，首段立即通知，积压分片复用完成中断唤醒的独立发送任务。连续突发结束后检查末段仍能独立发完，且写超时与 TX 溢出计数不增长。[主机回放](./ros2-freertos-performance#usb-tx-replay)可检查分片顺序与通知次数。
- 8 KiB RX 环在完整 USB 包可见后用静态二值信号量唤醒唯一的 XRCE 任务。零超时不会 sleep。正常发布截止为 4 ms，spin 后取消固定延迟。JointState 与 HardwareStatus 目标仍为 250 Hz。
- Agent 重连要核查新会话无旧输入残留、无初始命令回放、异步 TX 可继续推进。分别实测空闲、连续分片、大包突发、ping 和校时重合时的 `usb_wake`、`spin_work`、`publish_work`，再对比 P0 同工况。断连和时间跳变另做故障试验，不纳入正常稳态样本。
- executor 的正常 timeout 不再视为错误；其他 spin 错误连续 3 次才重连。
- 活动 session 每秒 ping 一次，20 ms 单次超时，连续 3 次失败才重连。
- 新增 `/stm32/microros_diagnostics`，暴露 session、错误及 USB 计数器。
- USB 初始化显式复位 OTG HS 外设，确保 VBUS 持续存在时软件复位后仍可重新枚举。
- USB FIFO flush 轮询限制为 100000 次，避免异常 `TXFFLSH` 将 EP0 中断阻塞约 16 秒。
- 保持命令 HOLD 超时 100 ms、COMMAND_LOSS_LATCHED 500 ms，不放宽电机保护。

## 构建与烧录

```bash
cmake --preset Debug
cmake --build build/Debug
./scripts/flash.sh
```

烧录后重新给 STM32 上电，确认 Jetson 出现对应 `/dev/serial/by-id/...`，并启动
`micro-ros-agent-stm32h723.service`。

## 无运动负载验证

采用 [P4 紧凑反馈](./ros2-interface#紧凑反馈)时，先在 Jetson 的同一隔离域启动转换节点并核对唯一发布者。脚本继续计数标准 JointState，板端诊断统计实际选用的反馈流。原始路径与转换路径分别留档。运行时读 `MotorControlStatus.protocol_version` 必须为 4，启动标识和控制代次均非零。IDL 的历史常量 `PROTOCOL_VERSION=2` 无法判断当前固件能力。

脚本只发送 `MODE_DISABLE` 和全零数组，不会使能电机。**它会请求全局停机**，只在机械臂已支撑、输出已关闭且没有其他命令源的隔离环境运行。脚本要求唯一状态源、无其他命令发布者、无租约或所有者、已禁用且无故障。两类状态中已接纳的序号必须相同。非零旧序号还要求近期关闭证明。后续序号按 uint32 递增并跳过 0。ROS 图检查不能替代现场隔离。

```bash
source /opt/ros/humble/setup.bash
source ~/Project/microros_ws/install/setup.bash
source ~/Project/leader_follower/install/setup.bash
python3 scripts/test_microros_session_load.py --rate 100 --duration 60
```

- 支持 1～250 Hz、10～3600 秒。实发频率偏差不超过 5%，JointState 与 HardwareStatus 分别至少 200 Hz，主机最大空档不超过 100 ms。MotorControlStatus 空档上限 250 ms，诊断空档上限 2.2 秒。按单调时钟检查尾部停更。
- 检查全部 24 项 v2 诊断的结构，记录原始值。会话、boot、控制和校时代次必须稳定，时钟处于同步状态，发布和校时成功计数推进，spin、ping、发布、USB 与校时错误无新增。状态始终为 DISABLE，无故障和已使能轴。
- 相邻新接纳序号的最大间隔为 100 ms 或 2.5 个发送周期中的较大者，至少一半发送序号在 HardwareStatus 中被直接观察到。快照可能跳过中间值，`unobserved` 不能直接解释为丢包。`first_status_us` 是主机发出至第一次见到相同序号的主机单调时钟时差，报告 P50、P95、P99 和最大值。
- 末帧后冻结序号，2.2 秒内须看到最后一个序号被接纳、相同序号的 MotorControlStatus 带 `disabled_verified` 和新诊断。连续 DISABLE 会重新开始停机证明，不能用负载中的单次值判定通过。同步检查 Agent。

```bash
journalctl -u micro-ros-agent-stm32h723.service --since "2 minutes ago" \
  | grep -E 'delete_client|create_client'
```

完整 ros2_control 验证先使用默认 100 Hz controller update rate，受管轨迹再分组评估 200 或 250 Hz。正常运行不应周期性重建 session。
同样，[生产插件激活时](https://github.com/phamstered/rebotarm-ros2-stack/blob/d5db167/src/plugin/microros_stm32h723_bridge/src/micro_ros_system.cpp#L473-L506)会读取固件已接纳的 `last_command_sequence` 并从后续序号发送。MCU 重启仍须核对新的身份和驱动状态，旧租约不能沿用。

## 2026-08-31 实测结果

Debug 固件通过 ST-Link 写入并校验。Jetson 重新枚举为 `0483:5740`，Agent 创建
`/stm32h723_motor_bridge`。空载基线 JointState 为约 250.4 Hz。随后以 100 Hz
持续发送 60 秒全零 `MODE_DISABLE`：JointState 实收 250.4 Hz，最大主机空档
18.3 ms；`session_generation=1` 保持不变，spin、ping、publish、USB RX/TX
overflow 和 write timeout 均为 0，TX 队列峰值 740/16383 字节。同期 Agent 日志
无新增 `delete_client/create_client`，内核日志无 USB disconnect/error。追加 30 秒
双 Topic 验收时，JointState 与 HardwareStatus 均为 250.4 Hz，最大主机空档分别为
9.5 ms 和 9.6 ms，诊断计数仍未增加。

## 持续校时验证

时钟逻辑可离线测试：

```bash
cc -std=c11 -Wall -Wextra -Werror -ICore/Inc scripts/test_clock_sync.c -o /tmp/clock-sync-test
/tmp/clock-sync-test
```

Debug 和 Release 均需构建。新增诊断采用接口文档定义的 24 项 v2。
硬件未烧录前不能宣称校时空档或现场 TF 已修复。烧录仍须先安全停机并核验
STM32H723VGTx、ST-Link 目标和 0x08000000 地址。

长期验收目标为全零 DISABLE 100 Hz 连续运行至少 30 分钟。使用 `python3 scripts/test_microros_session_load.py --rate 100 --duration 1800`，先验证 60 秒再做长测。200 和 250 Hz 单独重复，分段重启不能替代连续验证。详见[七轴控制优化方案](./ros2-freertos-performance)。
