#include "bsp_fdcan.h"
#include <string.h>
#include "motor_timing.h"
#include "FreeRTOS.h"
#include "task.h"

extern FDCAN_HandleTypeDef hfdcan1;
extern FDCAN_HandleTypeDef hfdcan2;

typedef struct {
    BspFdcanFrame frames[BSP_FDCAN_RX_QUEUE_DEPTH];
#if MOTOR_TIMING_TRACE
    MotorTimingStamp arrived[BSP_FDCAN_RX_QUEUE_DEPTH];
#endif
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint32_t overflow_count, peak;
} BspFdcanRxQueue;

/* ISR 单生产者、任务单消费者的静态环形队列。 */
static BspFdcanRxQueue fdcan1_rx_queue;
static TaskHandle_t fdcan1_rx_task_handle = NULL;
static volatile uint32_t fdcan1_fifo_peak, fdcan1_lost_events, fdcan1_invalid_frames;

static BspFdcanRxQueue fdcan2_rx_queue;
static TaskHandle_t fdcan2_rx_task_handle = NULL;

static uint32_t fdcan_dlc_from_length(uint32_t len)
{
    static const uint32_t dlc[9] = {
        FDCAN_DLC_BYTES_0, FDCAN_DLC_BYTES_1, FDCAN_DLC_BYTES_2,
        FDCAN_DLC_BYTES_3, FDCAN_DLC_BYTES_4, FDCAN_DLC_BYTES_5,
        FDCAN_DLC_BYTES_6, FDCAN_DLC_BYTES_7, FDCAN_DLC_BYTES_8
    };
    return dlc[(len <= 8U) ? len : 8U];
}

static uint8_t fdcan_length_from_dlc(uint32_t dlc)
{
    /* HAL_FDCAN_GetRxMessage returns the raw DLC code (0..15), not the
     * shifted FDCAN_DLC_BYTES_x value used when transmitting. */
    uint32_t code = (dlc <= 0x0FU) ? dlc : (dlc >> 16U);
    return (uint8_t)((code <= 8U) ? code : 0U);
}

static bool fdcan_queue_push_from_isr(BspFdcanRxQueue *queue,
                                      const BspFdcanFrame *frame)
{
    uint8_t next = (uint8_t)((queue->head + 1U) % BSP_FDCAN_RX_QUEUE_DEPTH);
    if (next == queue->tail) {
        queue->overflow_count++;
        MT_LOG(MT_CAN_DROP, 0U, frame->id, queue == &fdcan1_rx_queue ? 1U : 2U);
        return false;
    }

#if MOTOR_TIMING_TRACE
    if (queue == &fdcan1_rx_queue) {
        queue->arrived[queue->head] = motor_timing_stamp();
        MT_LOG(MT_CAN_RX, 0U, frame->id, frame->len);
    }
#endif
    queue->frames[queue->head] = *frame;
    __DMB();
    queue->head = next;
    uint32_t used = (next + BSP_FDCAN_RX_QUEUE_DEPTH - queue->tail) % BSP_FDCAN_RX_QUEUE_DEPTH;
    if (used > queue->peak) queue->peak = used;
    return true;
}

static uint8_t fdcan_queue_pop(BspFdcanRxQueue *queue, uint16_t *id, uint8_t *buf, uint32_t *received_ms)
{
    uint8_t tail = queue->tail;
    if (tail == queue->head) {
        return 0U;
    }

    __DMB();
    const BspFdcanFrame *frame = &queue->frames[tail];
#if MOTOR_TIMING_TRACE
    if (queue == &fdcan1_rx_queue) {
        MT_END(MT_RX_QUEUE, queue->arrived[tail]);
        MT_LOG(MT_CAN_POP, 0U, frame->id, frame->received_ms);
    }
#endif
    /* This slot is consumer-owned until the release below. Copy once and
     * let the compiler inline the common classic CAN eight-byte transfer. */
    uint8_t len = frame->len;
    *id = frame->id;
    if (received_ms) *received_ms = frame->received_ms;
    if (len == sizeof(frame->data)) memcpy(buf, frame->data, sizeof(frame->data));
    else memcpy(buf, frame->data, len);
    __DMB();
    queue->tail = (uint8_t)((tail + 1U) % BSP_FDCAN_RX_QUEUE_DEPTH);
    return len;
}

/**
************************************************************************
* @brief:      	bsp_can_filter_start(void)
* @param:       void
* @retval:     	void
* @details:    	配置FDCAN1/FDCAN2滤波器并启动
************************************************************************
**/
void bsp_can_filter_start(void)
{
	FDCAN_FilterTypeDef fdcan_filter;

	/* FDCAN1: 接收所有标准ID */
	fdcan_filter.IdType = FDCAN_STANDARD_ID;
	fdcan_filter.FilterIndex = 0;
	fdcan_filter.FilterType = FDCAN_FILTER_MASK;
	fdcan_filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
	fdcan_filter.FilterID1 = 0x00;
	fdcan_filter.FilterID2 = 0x00;

	HAL_FDCAN_ConfigFilter(&hfdcan1, &fdcan_filter);
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan1, FDCAN_CFG_RX_FIFO0, 1);
	HAL_FDCAN_Start(&hfdcan1);
	HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
        FDCAN_IT_RX_FIFO0_MESSAGE_LOST, 0);

	/* FDCAN2: 接收所有标准ID */
	fdcan_filter.FilterIndex = 0;
	HAL_FDCAN_ConfigFilter(&hfdcan2, &fdcan_filter);
	HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE);
	HAL_FDCAN_ConfigFifoWatermark(&hfdcan2, FDCAN_CFG_RX_FIFO0, 1);
	HAL_FDCAN_Start(&hfdcan2);
	HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);
}
/**
************************************************************************
* @brief:      	fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
* @param:       hfdcan：FDCAN句柄
* @param:       id：CAN设备ID
* @param:       data：发送的数据
* @param:       len：发送的数据长度
* @retval:     	0成功，1失败
* @details:    	发送Classic CAN数据帧
************************************************************************
**/
uint8_t fdcanx_send_data(FDCAN_HandleTypeDef *hfdcan, uint16_t id, uint8_t *data, uint32_t len)
{
    FDCAN_TxHeaderTypeDef pTxHeader;
    pTxHeader.Identifier = id;
    pTxHeader.IdType = FDCAN_STANDARD_ID;
    pTxHeader.TxFrameType = FDCAN_DATA_FRAME;
    pTxHeader.DataLength = fdcan_dlc_from_length(len);
    pTxHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
    pTxHeader.BitRateSwitch = FDCAN_BRS_OFF;
    pTxHeader.FDFormat = FDCAN_CLASSIC_CAN;
    pTxHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
    pTxHeader.MessageMarker = 0;

	if(HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &pTxHeader, data) != HAL_OK)
		return 1;
	return 0;
}
/**
************************************************************************
* @brief:      	fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rec_id, uint8_t *buf)
* @param:       hfdcan：FDCAN句柄
* @param:       rec_id：接收到的CAN ID
* @param:       buf：接收数据缓存
* @retval:     	接收到的数据长度，0表示无数据
* @details:    	从RX FIFO0接收数据
************************************************************************
**/
uint8_t fdcanx_receive(FDCAN_HandleTypeDef *hfdcan, uint16_t *rec_id, uint8_t *buf)
{
    /* HAL copies DLCtoBytes[dlc] before returning the header. The caller's
     * classic CAN payload holds only eight bytes. Never truncate into it. */
    FDCAN_RxHeaderTypeDef header;
    uint8_t payload[64];
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &header, payload) != HAL_OK ||
        header.IdType != FDCAN_STANDARD_ID || header.RxFrameType != FDCAN_DATA_FRAME ||
        header.FDFormat != FDCAN_CLASSIC_CAN) return 0U;
    uint8_t len = fdcan_length_from_dlc(header.DataLength);
    if (!len) return 0U;
    *rec_id = (uint16_t)header.Identifier;
    memcpy(buf, payload, len);
    return len;
}

/**
************************************************************************
* @brief:      	fdcan1_register_rx_task(TaskHandle_t handle)
* @param:       handle: 需要在FDCAN1接收时通知的FreeRTOS任务句柄
* @retval:     	void
* @details:    	注册任务句柄，FDCAN1收到数据时通过TaskNotify通知该任务
************************************************************************
**/
void fdcan1_register_rx_task(TaskHandle_t handle)
{
	fdcan1_rx_task_handle = handle;
}

/**
************************************************************************
* @brief:      	fdcan1_get_rx_data(uint16_t *id, uint8_t *buf)
* @param:       id: 接收到的CAN ID
* @param:       buf: 接收数据缓存（至少8字节）
* @retval:     	接收到的数据长度，0表示无新数据
* @details:    	获取FDCAN1最新接收数据（从RX回调中读取）
************************************************************************
**/
uint8_t fdcan1_get_rx_data(uint16_t *id, uint8_t *buf)
{
	return fdcan_queue_pop(&fdcan1_rx_queue, id, buf, NULL);
}

uint8_t fdcan1_get_rx_data_at(uint16_t *id, uint8_t *buf, uint32_t *received_ms)
{
    return fdcan_queue_pop(&fdcan1_rx_queue, id, buf, received_ms);
}

bool fdcan1_tx_empty(void)
{
    /* No queued slots and no outstanding transmit request, including the last
     * frame that may still be arbitrating/transmitting on the wire. */
    return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1) == hfdcan1.Init.TxFifoQueueElmtsNbr &&
        hfdcan1.Instance->TXBRP == 0U;
}

void fdcan1_watch_stop_drain(bool wait)
{
    /* Only the motor task arms TFE. RX already uses interrupt line 0.
     * Leave RX and the other controller untouched. */
    bool armed = __HAL_FDCAN_GET_IT_SOURCE(&hfdcan1, FDCAN_IT_TX_FIFO_EMPTY) != 0U;
    if (!wait) {
        if (armed) __HAL_FDCAN_DISABLE_IT(&hfdcan1, FDCAN_IT_TX_FIFO_EMPTY);
        return;
    }
    if (armed || !fdcan1_rx_task_handle) return;

    /* Discard the previous batch's flag BEFORE sampling. If the current
     * batch finished already, post the hint directly. A later drain latches
     * TFE even in the window between the sample and enabling its source. */
    __HAL_FDCAN_CLEAR_FLAG(&hfdcan1, FDCAN_FLAG_TX_FIFO_EMPTY);
    if (fdcan1_tx_empty()) {
        (void)xTaskNotifyGive(fdcan1_rx_task_handle);
    } else {
        __HAL_FDCAN_ENABLE_IT(&hfdcan1, FDCAN_IT_TX_FIFO_EMPTY);
    }
}

void HAL_FDCAN_TxFifoEmptyCallback(FDCAN_HandleTypeDef *hfdcan)
{
    if (hfdcan != &hfdcan1) return;
    /* HAL has acknowledged the flag. No queue operations or proof in the ISR. */
    __HAL_FDCAN_DISABLE_IT(hfdcan, FDCAN_IT_TX_FIFO_EMPTY);
    if (fdcan1_rx_task_handle) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(fdcan1_rx_task_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

uint32_t fdcan1_tx_free(void)
{
    return HAL_FDCAN_GetTxFifoFreeLevel(&hfdcan1);
}

uint32_t fdcan1_get_rx_overflow_count(void)
{
    return fdcan1_rx_queue.overflow_count;
}

/**
************************************************************************
* @brief:      	fdcan2_register_rx_task(TaskHandle_t handle)
* @param:       handle: 需要在FDCAN2接收时通知的FreeRTOS任务句柄
* @retval:     	void
* @details:    	注册任务句柄，FDCAN2收到数据时通过TaskNotify通知该任务
************************************************************************
**/
void fdcan2_register_rx_task(TaskHandle_t handle)
{
	fdcan2_rx_task_handle = handle;
}

/**
************************************************************************
* @brief:      	fdcan2_get_rx_data(uint16_t *id, uint8_t *buf)
* @param:       id: 接收到的CAN ID
* @param:       buf: 接收数据缓存（至少8字节）
* @retval:     	接收到的数据长度，0表示无新数据
* @details:    	获取FDCAN2最新接收数据（从RX回调中读取）
************************************************************************
**/
uint8_t fdcan2_get_rx_data(uint16_t *id, uint8_t *buf)
{
	return fdcan_queue_pop(&fdcan2_rx_queue, id, buf, NULL);
}

uint32_t fdcan2_get_rx_overflow_count(void)
{
    return fdcan2_rx_queue.overflow_count;
}

void fdcan1_get_rx_stats(BspFdcanRxStats *stats)
{
    taskENTER_CRITICAL();
    stats->fifo_lost_events = fdcan1_lost_events;
    stats->software_overflows = fdcan1_rx_queue.overflow_count;
    stats->fifo_peak = fdcan1_fifo_peak;
    stats->queue_peak = fdcan1_rx_queue.peak;
    stats->invalid_frames = fdcan1_invalid_frames;
    taskEXIT_CRITICAL();
}

static void fdcan1_rx_callback(uint32_t flags)
{
    /* HAL clears RF0N before dispatch. Drain the entry watermark only,
     * leaving arrivals during the copy for their own pending interrupt. */
    uint32_t count = HAL_FDCAN_GetRxFifoFillLevel(&hfdcan1, FDCAN_RX_FIFO0);
    if (flags & FDCAN_IT_RX_FIFO0_MESSAGE_LOST) {
        fdcan1_lost_events++;
        MT_LOG(MT_RX_LOST, 0U, count, fdcan1_lost_events);
    }
    if (count > hfdcan1.Init.RxFifo0ElmtsNbr) count = hfdcan1.Init.RxFifo0ElmtsNbr;
    if (count > fdcan1_fifo_peak) fdcan1_fifo_peak = count;
    bool queued = false;
    for (uint32_t i = 0; i < count; ++i) {
        BspFdcanFrame frame = {0};
        frame.received_ms = HAL_GetTick();
        frame.len = fdcanx_receive(&hfdcan1, &frame.id, frame.data);
        if (frame.len == 0U) {
            fdcan1_invalid_frames++;
            continue;
        }
        if (fdcan_queue_push_from_isr(&fdcan1_rx_queue, &frame)) queued = true;
    }
    if (queued && fdcan1_rx_task_handle != NULL) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(fdcan1_rx_task_handle, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

static void fdcan2_rx_callback(void)
{
	BspFdcanFrame frame = {0};
	frame.received_ms = HAL_GetTick();
	frame.len = fdcanx_receive(&hfdcan2, &frame.id, frame.data);
	if(frame.len > 0U)
	{
		fdcan_queue_push_from_isr(&fdcan2_rx_queue, &frame);
		/* 通知注册的接收任务 */
		BaseType_t xHigherPriorityTaskWoken = pdFALSE;
		if(fdcan2_rx_task_handle != NULL)
		{
			vTaskNotifyGiveFromISR(fdcan2_rx_task_handle, &xHigherPriorityTaskWoken);
			portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
		}
	}
}

void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
    if(hfdcan == &hfdcan1)
	{
		fdcan1_rx_callback(RxFifo0ITs);
	}
	else if(hfdcan == &hfdcan2)
	{
		fdcan2_rx_callback();
	}
}
