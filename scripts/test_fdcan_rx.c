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
    FDCAN_DLC_BYTES_0 = 0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2, FDCAN_DLC_BYTES_3,
    FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5, FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
};
#define HAL_FDCAN_ConfigFilter(h, f) ((void)(f))
#define HAL_FDCAN_ConfigGlobalFilter(...) ((void)0)
#define HAL_FDCAN_ConfigFifoWatermark(...) ((void)0)
#define HAL_FDCAN_Start(...) ((void)0)
#define HAL_FDCAN_ActivateNotification(h, m, b) do { if ((h) == &hfdcan1) flags = (m); } while (0)
#define HAL_FDCAN_AddMessageToTxFifoQ(h, hdr, buf) ((void)(h), (void)(hdr), (void)(buf), HAL_OK)
#define HAL_FDCAN_GetTxFifoFreeLevel(h) ((h)->Init.TxFifoQueueElmtsNbr)
#define FDCAN_FILTER_MASK 0
#define FDCAN_FILTER_TO_RXFIFO0 0
typedef struct {
    uint32_t IdType, FilterIndex, FilterType, FilterConfig, FilterID1, FilterID2;
} FDCAN_FilterTypeDef;
typedef struct {
    uint32_t Identifier, IdType, TxFrameType, RxFrameType, DataLength, ErrorStateIndicator;
    uint32_t BitRateSwitch, FDFormat, TxEventFifoControl, MessageMarker;
} FDCAN_RxHeaderTypeDef, FDCAN_TxHeaderTypeDef;
FDCAN_HandleTypeDef hfdcan1 = {.Init.RxFifo0ElmtsNbr = 8U}, hfdcan2;
static FDCAN_RxHeaderTypeDef fifo[64];
static uint32_t read_pos, pushed, flags, wakes, tick, arrivals;
uint32_t HAL_GetTick(void) { return tick++; }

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
    puts("FDCAN interrupt watermark, event coalescing, overflow and DLC tests passed");
}
