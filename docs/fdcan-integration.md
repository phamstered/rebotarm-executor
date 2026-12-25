# FDCAN 通信集成文档

::: warning 现行总线
电机桥的 FDCAN1/FDCAN2 使用经典 CAN。`Core/Src/main.c` 中
`FrameFormat = FDCAN_FRAME_CLASSIC`；`User/bsp_fdcan.c` 发送时
`FDFormat = FDCAN_CLASSIC_CAN`、`BitRateSwitch = FDCAN_BRS_OFF`。仲裁速率
1 Mbit/s。两路均已初始化并启动。第一条机械臂仅通过 FDCAN1 控制七轴，周期为 4 ms。
FDCAN2 保留给第二条机械臂，当前电机桥不向该口转发第一条臂的目标、轮询或停机帧。
现行控制与停机行为见 [ROS 2 接口](./ros2-interface)，[单路调度与测量](./ros2-freertos-performance)保留相同接线。
下文从「概述」起保留早期 FD + BRS 迁移笔记，其中的 5 Mbit/s 数据段、
`StartCanDemoTask` 和 FDCAN2 未初始化的说明均不适用于当前构建。
:::

现行 FDCAN1 共有 8 个发送槽。七轴 MIT 重新使能时，若本周期的反馈轮询占用了
所需空间，控制任务会等到后续周期重新检查所有使能条件。详见
[使能排队和超时](./ros2-interface#can-控制周期与总线负载)。

### FDCAN1 停机排空

仅在运行时 STOP 遇到满 FIFO 或最后一批已入队时，电机任务开启一次
`FDCAN_IT_TX_FIFO_EMPTY`。已有等待时保留待处理中断，首次开启前先清旧 TFE 并检查
空槽数与 TXBRP。若此时已经排空，直接通知本任务。检查后、开启前发生的排空由硬件标志保留。
HAL 清标志后调用 `HAL_FDCAN_TxFifoEmptyCallback`，回调关闭该中断源并唤醒电机任务。
沿用现有 FDCAN1 中断线和优先级。FDCAN2、普通控制帧和启动阻塞流程不启用这项通知。

任务复查后才能继续发送剩余 STOP 帧或记下排空时刻。提前唤醒会重新检查，丢失通知仍有
4 ms 控制期限兜底。只有收到严格晚于排空时刻、足够新且全部报告关闭的七轴反馈，才可
给出停机证明。发送 FIFO 空事件没有逐帧时间戳，`TxEventsNbr` 仍为零。

### 当前 FDCAN1 接收与排队

- ISR 在入口采样 FIFO0 水位，按配置最多取 8 帧并合并通知。HAL 按 DLC 复制，先用最大载荷的暂存区，再检查标准 ID、数据帧、经典 CAN 和 1～8 字节。电机协议仅消费 8 字节，短帧不会挡住同批后续回复。每帧记录 HAL 接收时间。
- 16 槽单生产者单消费者环保留一个空槽。满时丢弃新帧并计数。`fdcan1_get_rx_stats()` 分开给出硬件 FIFO 丢失事件、软件溢出、硬件与软件水位峰值、无效读取次数。多个硬件丢帧可能合并为一个标志，不能据此推断精确丢帧数。24 项 ROS 诊断不扩展。
- 出队直接从仍归消费者持有的槽复制 ID、可选接收时间和有效载荷，复制完经屏障才归还槽。8 字节走固定长度复制，短帧只复制实际长度。两个接口的外设过滤器和接收布局不变。
- 运行时电机桥由连续的 `0x11..0x17` 直接算出轴号。台架记录仍在筛选前进行。8 字节帧的寄存器标记只判一次，保留原有的高字节范围、读回 `0x33`、写确认 `0x55` 及事务校验。实测使能掩码与选轴掩码按位比较，遇到意外使能时仍按原时序检查并请求整臂停止。
- 电机任务是唯一消费者。收到通知时处理反馈和停机，运动目标、使能与轮询仍只在 4 ms 截止时处理。启动与零点维护期间由同一任务的阻塞寄存器流程消费。单 tick 超过 12 次事件唤醒时先处理待发 STOP，再让出一拍 RTOS tick。正常控制不等待总线排空。
- 本轮未改引脚、IRQ 优先级、消息 RAM 或路由。验证时对照 ISR 入队、任务取出和 TX 入队记录，用物理总线分析仪独立检查线上时刻。

## 概述

将 dm-mc02 项目的 FDCAN 实现迁移到 rebotarm_executor，配置 FDCAN1 为 CAN FD + BRS 模式，实现周期性 CAN 数据发送。

## 架构

```
┌─────────────────────────────────────────────────┐
│              FreeRTOS 任务层                      │
│  StartCanDemoTask (100ms 周期)                   │
│    └─ fdcanx_send_data(&hfdcan1, 0x100, ...)    │
├─────────────────────────────────────────────────┤
│              BSP 驱动层 (User/)                   │
│  bsp_fdcan.c                                     │
│    ├─ bsp_can_filter_start()  滤波器+启动        │
│    ├─ fdcanx_send_data()      发送 API           │
│    ├─ fdcanx_receive()        接收 API           │
│    └─ HAL_FDCAN_RxFifo0Callback()  RX 回调       │
├─────────────────────────────────────────────────┤
│              HAL 驱动层                           │
│  main.c :: MX_FDCAN1_Init()  CubeMX 风格初始化   │
│  stm32h7xx_hal_msp.c         GPIO/时钟/NVIC      │
│  stm32h7xx_it.c              中断分发             │
├─────────────────────────────────────────────────┤
│              硬件层                               │
│  FDCAN1: PD0(RX) PD1(TX)  AF9                   │
└─────────────────────────────────────────────────┘
```

## FDCAN1 配置参数

| 参数 | 值 | 说明 |
|------|-----|------|
| 模式 | Normal, FD + BRS | CAN FD 带速率切换 |
| 自动重传 | 启用 | 发送失败自动重试 |
| Nominal 波特率 | **1Mbps** | PSC=1, Seg1=59, Seg2=20, SJW=20 |
| Data 波特率 | **5Mbps** | PSC=1, Seg1=13, Seg2=2, SJW=2 |
| 滤波器 | 1 个标准 ID 滤波器 | Mask 模式，接受所有 ID → RxFIFO0 |
| RxFIFO0 深度 | 8 元素 | 8 字节/元素 |
| TX FIFO 队列 | 8 元素 | FIFO 模式 |
| 中断优先级 | 6 | ≥ 5 兼容 FreeRTOS API |

## 修改的文件

### 新增文件

| 文件 | 说明 |
|------|------|
| `User/bsp_fdcan.h` | BSP 驱动头文件：API 声明 |
| `User/bsp_fdcan.c` | BSP 驱动实现：滤波器、启动、发送、接收、RX 回调 |

### 修改的文件

| 文件 | 修改内容 |
|------|----------|
| `Core/Src/main.c` | FDCAN1 配置改为 CAN FD (1M/5M)，添加 `#include "bsp_fdcan.h"`，调用 `bsp_can_filter_start()`，创建 CAN demo 任务 |
| `Core/Src/freertos.c` | 添加 `#include "bsp_fdcan.h"`，实现 `StartCanDemoTask()` |
| `Core/Src/stm32h7xx_it.c` | 添加 `#include "bsp_fdcan.h"`，`FDCAN1_IT0_IRQHandler` 和 `FDCAN1_IT1_IRQHandler` |
| `Core/Src/stm32h7xx_hal_msp.c` | FDCAN1_MspInit USER CODE 区添加 NVIC 配置（优先级 6） |
| `cmake/stm32cubemx/CMakeLists.txt` | `User/` 加入 include path，`bsp_fdcan.c` 加入源文件列表 |

## 关键实现细节

### 初始化流程

```c
// main.c 中
MX_FDCAN1_Init();           // CubeMX 风格：配置 FDCAN1 寄存器参数
bsp_can_filter_start();     // BSP：配置滤波器 → HAL_FDCAN_Start → 使能 RX 中断

// 然后 osKernelInitialize() 启动 FreeRTOS
// RTOS_THREADS 区创建 StartCanDemoTask
```

### 发送 API

```c
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id,
                          uint8_t *data, uint32_t len);
// 返回 0 成功，1 失败
// 支持 CAN FD DLC: 8/12/16/20/24/32/48/64 字节
// 自动设置 FD + BRS 标志
```

### 接收回调

```c
// bsp_fdcan.c 中注册的回调
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs);
// FDCAN1 收到数据时自动调用 fdcan1_rx_callback()
```

### CAN Demo 任务

```c
void StartCanDemoTask(void *argument)
{
  uint8_t tx_data[8] = {0};
  uint32_t counter = 0;
  for(;;)
  {
    // 前 4 字节：递增计数器（大端）
    // 后 4 字节：固定 0xAA 0xBB 0xCC 0xDD
    tx_data[0..3] = counter (big-endian);
    tx_data[4..7] = {0xAA, 0xBB, 0xCC, 0xDD};
    fdcanx_send_data(&hfdcan1, 0x100, tx_data, 8);
    counter++;
    osDelay(100);  // 100ms 周期
  }
}
```

## 构建和烧录

```bash
# 配置
cmake --preset Debug

# 编译
cmake --build build/Debug

# 烧录（OpenOCD + ST-Link）
openocd -f interface/stlink.cfg -f target/stm32h7x.cfg \
  -c "program build/Debug/rebotarm_executor.elf verify reset exit"
```

## 验证结果

- ✅ 编译通过（54/54 目标，仅 MX_FDCAN2_Init 未使用警告）
- ✅ OpenOCD 烧录 + verify OK
- ✅ USB CDC vofa 数据正常（确认固件运行）
- ✅ FDCAN1 每 100ms 发送 ID=0x100 的 CAN FD 帧

## USBCAN 监听配置

| 设置项 | 值 |
|--------|-----|
| CAN 通道 | CAN1 (PD0/PD1) |
| 协议 | CAN FD |
| Nominal 波特率 | 1 Mbps |
| Data 波特率 | 5 Mbps |
| 期望 CAN ID | 0x100 |
| 数据长度 | 8 字节 |
| 发送周期 | 100ms |

## 注意事项

1. **中断优先级**：FDCAN1 中断优先级设为 6（≥ `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5`），确保可以在中断回调中安全调用 FreeRTOS API
2. **FDCAN2 未使用**：main.c 中保留了 `MX_FDCAN2_Init()` 函数但未调用，编译会有 unused 警告
3. **滤波器配置**：当前接受所有标准 ID（FilterID1=0x00, FilterID2=0x00, Mask 模式），生产环境需按实际需求修改
4. **CAN FD DLC 映射**：`fdcanx_send_data()` 和 `fdcanx_receive()` 支持 8~64 字节的 CAN FD DLC 映射
5. **HAL FDCAN 源文件**：`stm32h7xx_hal_fdcan.c` 已在 STM32_Drivers 库中编译，无需额外添加
