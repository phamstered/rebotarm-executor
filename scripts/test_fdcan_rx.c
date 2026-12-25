/* Run the production ISR and consumer against a scripted HAL, no peripherals. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "bsp_fdcan.h"

typedef int BaseType_t;
#define pdFALSE 0
#define __DMB() ((void)0)
#define portYIELD_FROM_ISR(flag) assert(flag)
enum {
    HAL_OK = 0, FDCAN_STANDARD_ID = 0, FDCAN_DATA_FRAME = 0, FDCAN_CLASSIC_CAN = 0,
    FDCAN_RX_FIFO0 = 0, FDCAN_NO_TX_EVENTS, FDCAN_ESI_ACTIVE, FDCAN_BRS_OFF,
    FDCAN_IT_RX_FIFO0_NEW_MESSAGE = 1, FDCAN_IT_RX_FIFO0_MESSAGE_LOST = 2,
    FDCAN_IT_TX_FIFO_EMPTY = 4, FDCAN_FLAG_TX_FIFO_EMPTY = 4,
    FDCAN_DLC_BYTES_0 = 0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};
#define HAL_FDCAN_ConfigFilter(h, f) ((void)(f))
#define HAL_FDCAN_ConfigGlobalFilter(...) ((void)0)
#define HAL_FDCAN_ConfigFifoWatermark(...) ((void)0)
#define HAL_FDCAN_Start(...) ((void)0)
#define HAL_FDCAN_ActivateNotification(h, m, b) do { if ((h) == &hfdcan1) flags = (m); } while (0)
#define HAL_FDCAN_AddMessageToTxFifoQ(h, hdr, buf) ((void)(h), (void)(hdr), (void)(buf), HAL_OK)
#define HAL_FDCAN_GetTxFifoFreeLevel(h) (slots)
#define __HAL_FDCAN_GET_IT_SOURCE(h, mask) (flags & (mask))
#define __HAL_FDCAN_CLEAR_FLAG(h, mask) do { latched &= ~(mask); } while (0)
#define __HAL_FDCAN_ENABLE_IT(h, mask) enable_it(h, mask)
#define __HAL_FDCAN_DISABLE_IT(h, mask) do { assert((h) == &hfdcan1); flags &= ~(mask); } while (0)
#define FDCAN_FILTER_MASK 0
#define FDCAN_FILTER_TO_RXFIFO0 0
typedef struct {
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, RxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_RxHeaderTypeDef, FDCAN_TxHeaderTypeDef;
static HostCanRegisters registers;
FDCAN_HandleTypeDef hfdcan1 = {
    .Init = {.RxFifo0ElmtsNbr = 8U, .TxFifoQueueElmtsNbr = 8U}, .Instance = &registers
}, hfdcan2;
static FDCAN_RxHeaderTypeDef fifo[64];
static uint32_t read_pos, pushed, flags, wakes, tick, arrivals;
static uint32_t slots, latched, task_wakes;
static bool drain_before_enable;
uint32_t HAL_GetTick(void) { return tick++; }

static void enable_it(FDCAN_HandleTypeDef *h, uint32_t mask)
{
    assert(h == &hfdcan1 && mask == FDCAN_IT_TX_FIFO_EMPTY);
    if (drain_before_enable) {
        slots = 8;
        registers.TXBRP = 0;
        latched |= FDCAN_FLAG_TX_FIFO_EMPTY;
        drain_before_enable = false;
    }
    flags |= mask;
}

static void xTaskNotifyGive(TaskHandle_t task)
{
    assert(task == fifo);
    ++task_wakes;
}

static void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken)
{
    assert(task == fifo);
    ++wakes;
    *woken = 1;
}

static uint32_t HAL_FDCAN_GetRxFifoFillLevel(FDCAN_HandleTypeDef *h, uint32_t location)
{
    assert(h == &hfdcan1 && location == 0);
    return pushed - read_pos;
}

static void push(uint32_t dlc)
{
    fifo[pushed] = (FDCAN_RxHeaderTypeDef){.Identifier = 0x11 + pushed, .DataLength = dlc};
    ++pushed;
}

static int HAL_FDCAN_GetRxMessage(FDCAN_HandleTypeDef *h, uint32_t location,
                                  FDCAN_RxHeaderTypeDef *header, uint8_t *buf)
{
    assert(h == &hfdcan1 && !location && pushed > read_pos);
    *header = fifo[read_pos++];
    unsigned code = header->DataLength > 15 ? header->DataLength >> 16 : header->DataLength;
    memset(buf, header->Identifier, code > 8 ? 64 : code);
    if (arrivals) {
        push(8U);
        --arrivals;
    }
    return HAL_OK;
}

#include "../User/bsp_fdcan.c"

static void deliver_empty_irq(void)
{
    if ((flags & FDCAN_IT_TX_FIFO_EMPTY) && (latched & FDCAN_FLAG_TX_FIFO_EMPTY)) {
        latched &= ~FDCAN_FLAG_TX_FIFO_EMPTY;
        HAL_FDCAN_TxFifoEmptyCallback(&hfdcan1);
    }
}

static void test_exact_payload_copy(void)
{
    BspFdcanRxQueue queue = { .head = 15, .tail = 15 };
    for (unsigned n = 1; n <= 8; ++n) {
        BspFdcanFrame frame = { .id = 0x17, .len = n, .received_ms = UINT32_MAX - n };
        for (unsigned i = 0; i < n; ++i) frame.data[i] = (uint8_t)(n + i);
        assert(fdcan_queue_push_from_isr(&queue, &frame));
        uint8_t buf[10];
        memset(buf, 0xee, sizeof(buf));
        uint32_t at;
        uint16_t id;
        assert(fdcan_queue_pop(&queue, &id, buf + 1, &at) == n);
        assert(id == frame.id && at == frame.received_ms && queue.head == queue.tail);
        assert(buf[0] == 0xee && buf[n + 1] == 0xee && !memcmp(buf + 1, frame.data, n));
        assert(!fdcan_queue_pop(&queue, &id, buf, NULL));
    }
}

static void test_stop_drain_event(void)
{
    unsigned initial = wakes;
    assert(flags == 3 && task_wakes == 0);
    latched = FDCAN_FLAG_TX_FIFO_EMPTY; /* A previous idle batch. */
    slots = 8;
    registers.TXBRP = 1;
    fdcan1_watch_stop_drain(true);
    deliver_empty_irq();
    assert(!latched && flags == 7 && !task_wakes && wakes == initial);
    HAL_FDCAN_TxFifoEmptyCallback(&hfdcan2);
    assert(flags == 7 && wakes == initial);
    registers.TXBRP = 0;
    latched = FDCAN_FLAG_TX_FIFO_EMPTY;
    fdcan1_watch_stop_drain(true); /* Do not discard an already pending hint. */
    deliver_empty_irq();
    assert(!latched && flags == 3 && wakes == initial + 1);
    latched = FDCAN_FLAG_TX_FIFO_EMPTY;
    deliver_empty_irq();
    assert(wakes == initial + 1); /* One shot. */

    fdcan1_watch_stop_drain(true); /* Already empty while installing the watch. */
    assert(task_wakes == 1 && !latched && flags == 3);
    slots = 7;
    drain_before_enable = true;
    fdcan1_watch_stop_drain(true);
    deliver_empty_irq();
    assert(flags == 3 && wakes == initial + 2 && task_wakes == 1);
    slots = 0;
    fdcan1_watch_stop_drain(true);
    assert(flags == 7);
    fdcan1_watch_stop_drain(false);
    assert(flags == 3);
    fdcan1_register_rx_task(NULL);
    fdcan1_watch_stop_drain(true);
    assert(flags == 3 && task_wakes == 1 && wakes == initial + 2);
}

int main(void)
{
    bsp_can_filter_start();
    assert(flags == 3U);
    fdcan1_register_rx_task(fifo);
    tick = 100;
    push(8);
    push(15); /* HAL may write 64 bytes even before we inspect the DLC. */
    push(0);
    push(8U << 16U);
    push(8);
    fifo[4].FDFormat = 1;
    push(8);
    fifo[5].RxFrameType = 1;
    push(8);
    fifo[6].IdType = 1;
    push(8);
    arrivals = 1;
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, flags);
    assert(read_pos == 8 && pushed == 9 && wakes == 1);
    HAL_FDCAN_RxFifo0Callback(&hfdcan1, 1U);
    assert(read_pos == 9 && wakes == 2);
    const uint32_t ids[] = {0, 3, 7, 8};
    for (unsigned i = 0; i < 4; ++i) {
        uint8_t data[8];
        uint16_t id;
        uint32_t at;
        assert(fdcan1_get_rx_data_at(&id, data, &at) == 8U);
        assert(id == 0x11 + ids[i] && at == 100 + ids[i] && data[7] == id);
    }
    for (unsigned k = 0; k < 2; ++k) {
        for (unsigned i = 0; i < 8; ++i) push(8);
        HAL_FDCAN_RxFifo0Callback(&hfdcan1, 1U);
    }
    assert(wakes == 4);
    BspFdcanRxStats stats;
    fdcan1_get_rx_stats(&stats);
    assert(stats.fifo_peak == 8 && stats.queue_peak == 15 && stats.fifo_lost_events == 1);
    assert(stats.software_overflows == 1 && stats.invalid_frames == 5);
    test_stop_drain_event();
    test_exact_payload_copy();
    puts("FDCAN watermark, coalescing, overflow, DLC and one-shot STOP drain tests passed");
}
