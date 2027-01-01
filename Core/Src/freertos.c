/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "microros_clock_sync.h"
#include "microros_schedule.h"
#include "microros_usb_transport.h"
#include "motor_timing.h"
#include "vofa.h"
#include "cmsis_os2.h"
#include "bsp_fdcan.h"
#include "damiao_protocol.h"
#include "motor_bridge.h"
#include "motor_schedule.h"
#if MOTOR_BENCH_JOINT7_POSVEL
#include "motor_bench_ros.h"
#endif

// micro-ROS includes
#include <stdbool.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <uxr/client/transport.h>
#include <rmw_microxrcedds_c/config.h>
#include <rmw_microros/rmw_microros.h>
#include <std_msgs/msg/int32.h>
#include <std_msgs/msg/u_int32.h>
#include <std_msgs/msg/u_int32_multi_array.h>
#include <sensor_msgs/msg/joint_state.h>
#if MOTOR_COMPACT_FEEDBACK
#include <microros_stm32h723_bridge/msg/compact_joint_state.h>
#endif
#include <microros_stm32h723_bridge/msg/joint_command.h>
#include <microros_stm32h723_bridge/msg/joint_command_masked.h>
#include <microros_stm32h723_bridge/msg/hardware_status.h>
#include <microros_stm32h723_bridge/msg/joint_command_v2.h>
#include <microros_stm32h723_bridge/msg/motor_control_status.h>
#include <microros_stm32h723_bridge/srv/motor_control.h>
#if !MOTOR_BENCH_JOINT7_POSVEL
#include <microros_stm32h723_bridge/srv/read_motor_parameters.h>
#endif
#include <rosidl_runtime_c/string_functions.h>
#include <rosidl_runtime_c/primitives_sequence_functions.h>

// 电机控制代码已注释，仅保留 micro-ROS 功能
// #include "bsp_fdcan.h"
// #include "damiao_protocol.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
// micro-ROS 传输层函数声明（USB CDC）
extern bool cubemx_transport_open(struct uxrCustomTransport * transport);
extern bool cubemx_transport_close(struct uxrCustomTransport * transport);
extern size_t cubemx_transport_write(struct uxrCustomTransport* transport, const uint8_t * buf, size_t len, uint8_t * err);
extern size_t cubemx_transport_read(struct uxrCustomTransport* transport, uint8_t* buf, size_t len, int timeout, uint8_t* err);

// micro-ROS 内存分配器声明
extern void * microros_allocate(size_t size, void * state);
extern void microros_deallocate(void * pointer, void * state);
extern void * microros_reallocate(void * pointer, size_t size, void * state);
extern void * microros_zero_allocate(size_t number_of_elements, size_t size_of_element, void * state);
/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static TaskHandle_t motor_control_task;
volatile uint32_t motor_missed_periods, motor_event_throttles;

static void wake_for_stop(void)
{
  if (motor_control_task && motor_bridge_stop_pending()) {
    xTaskNotifyGive(motor_control_task);
  }
}

void StartMotorControlTask(void *argument)
{
  (void)argument;
  _Static_assert(sizeof(TickType_t) == sizeof(uint32_t), "expected a 32-bit tick");
  const uint32_t period = pdMS_TO_TICKS(MOTOR_BRIDGE_CONTROL_PERIOD_MS);
  motor_control_task = xTaskGetCurrentTaskHandle();
  fdcan1_register_rx_task(motor_control_task);
  motor_bridge_init();
  uint32_t deadline = xTaskGetTickCount();
  MotorEventBudget events = {0};
  for (;;) {
    uint32_t now = xTaskGetTickCount();
    if (motor_deadline_due(now, deadline)) {
      bool maintenance = motor_bridge_control_step(HAL_GetTick());
      uint32_t end = xTaskGetTickCount();
      if (maintenance) {
        deadline = end + period;
        motor_bridge_service_events(HAL_GetTick());
      } else {
        uint32_t skipped = motor_advance_deadline(&deadline, end, period);
        if (skipped) {
#if MOTOR_TRACK_SMOOTHING
          motor_bridge_skip_track_history();
#endif
          motor_missed_periods += skipped;
          MT_LOG(MT_SKIP, 0U, skipped, motor_missed_periods);
        }
      }
      continue;
    }
    if (ulTaskNotifyTake(pdTRUE, deadline - now)) {
      now = xTaskGetTickCount();
      if (motor_deadline_due(now, deadline)) continue;
      /* Bound high-priority work even under unrelated CAN floods. STOP is
       * always serviced before yielding a tick to lower priority tasks. */
      if (!motor_event_allowed(&events, now)) {
        motor_event_throttles++;
        if (motor_bridge_stop_pending()) motor_bridge_service_events(HAL_GetTick());
        vTaskDelay(1U);
        if (motor_deadline_due(xTaskGetTickCount(), deadline)) continue;
      }
      motor_bridge_service_events(HAL_GetTick());
    }
  }
}

void StartSafetyTask(void *argument)
{
  (void)argument;
  TickType_t wake = xTaskGetTickCount();
  for (;;) {
    motor_bridge_safety_step(HAL_GetTick());
    wake_for_stop();
    vTaskDelayUntil(&wake, pdMS_TO_TICKS(10U));
  }
}

/**
  * @brief  vofa demo task - 已禁用，USB CDC 供 micro-ROS 使用
  */
// void StartVofaTask(void *argument)
// {
//   for(;;)
//   {
//     vofa_demo();
//     osDelay(10);
//   }
// }

/**
  * @brief  CAN1 发送任务 - 每100ms发送递增数据到CAN1
  *         CAN ID: 0x100, 8 bytes
  */
extern FDCAN_HandleTypeDef hfdcan1;

#define DAMIAO_TEST_MOTOR_ID          0x01U
#define DAMIAO_TEST_KP                8.0f
#define DAMIAO_TEST_KD                2.0f
#define DAMIAO_TEST_ROTATION_RAD      6.283185307f
#define DAMIAO_TEST_RAMP_RAD_S        0.5f
#define DAMIAO_TEST_PERIOD_MS         20U
#define DAMIAO_TEST_FEEDBACK_LIMIT_MS 100U

static const DamiaoLimits damiao_test_limits = {
  .p_min = -12.5f,
  .p_max = 12.5f,
  .v_min = -30.0f,
  .v_max = 30.0f,
  .t_min = -5.0f,
  .t_max = 5.0f
};

static DamiaoMotorState damiao_test_motor;
volatile float damiao_test_phase;
volatile float damiao_test_target;
volatile float damiao_test_vbus;
volatile uint32_t damiao_test_status;

static int damiao_test_can_send(uint16_t can_id, const uint8_t *data, void *ctx)
{
  (void)ctx;
  return fdcanx_send_data(&hfdcan1, can_id, (uint8_t *)data, DAMIAO_DLC) == 0U
      ? 0 : -1;
}

static int damiao_test_can_recv(uint16_t *can_id, uint8_t *data,
                                uint32_t timeout_ms, void *ctx)
{
  (void)ctx;
  uint32_t start = HAL_GetTick();
  for (;;) {
    if (fdcan1_get_rx_data(can_id, data) == DAMIAO_DLC) {
      return 0;
    }
    uint32_t elapsed = HAL_GetTick() - start;
    if (elapsed >= timeout_ms) {
      return -1;
    }
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms - elapsed)) == 0U) {
      return -1;
    }
  }
}

static void damiao_test_sleep(uint32_t ms, void *ctx)
{
  (void)ctx;
  osDelay(ms);
}

static void damiao_test_telemetry(float phase, float target)
{
  damiao_test_phase = phase;
  damiao_test_target = target;
  damiao_test_status = damiao_test_motor.last_feedback.status_code;
  vofa_send_data(0U, phase);
  vofa_send_data(1U, target);
  vofa_send_data(2U, damiao_test_motor.last_feedback.pos);
  vofa_send_data(3U, damiao_test_motor.last_feedback.vel);
  vofa_send_data(4U, damiao_test_motor.last_feedback.torq);
  vofa_sendframetail();
}

static void damiao_test_disable_forever(float error_code)
{
  for (;;) {
    (void)damiao_motor_disable(&damiao_test_motor, damiao_test_can_send, NULL);
    damiao_test_telemetry(error_code, 0.0f);
    osDelay(100U);
  }
}

static bool damiao_test_feedback_safe(float target)
{
  const DamiaoFeedback *feedback = &damiao_test_motor.last_feedback;
  return damiao_test_motor.has_feedback &&
      isfinite(feedback->pos) && isfinite(feedback->vel) &&
      isfinite(feedback->torq) &&
      feedback->status_code == DAMIAO_STATUS_ENABLED &&
      fabsf(feedback->pos) <= 7.0f &&
      fabsf(feedback->pos - target) <= 0.50f &&
      fabsf(feedback->vel) <= 1.50f && fabsf(feedback->torq) <= 1.0f;
}

static bool damiao_test_run_ramp(float phase, float from, float to)
{
  uint8_t command[DAMIAO_DLC];
  uint32_t start = HAL_GetTick();
  float distance = fabsf(to - from);
  uint32_t duration_ms = (uint32_t)(distance / DAMIAO_TEST_RAMP_RAD_S * 1000.0f);

  while ((uint32_t)(HAL_GetTick() - start) <= duration_ms) {
    uint32_t cycle_start = HAL_GetTick();
    float progress = duration_ms == 0U ? 1.0f :
        (float)(cycle_start - start) / (float)duration_ms;
    if (progress > 1.0f) progress = 1.0f;
    float target = from + (to - from) * progress;
    damiao_encode_mit_cmd(target, 0.0f, 0.0f, DAMIAO_TEST_KP, DAMIAO_TEST_KD,
                          &damiao_test_limits, command);
    if (damiao_test_can_send(DAMIAO_TEST_MOTOR_ID, command, NULL) != 0) {
      return false;
    }

    bool received = false;
    uint32_t feedback_start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - feedback_start) < DAMIAO_TEST_FEEDBACK_LIMIT_MS) {
      uint16_t can_id;
      uint8_t data[DAMIAO_DLC];
      if (damiao_test_can_recv(&can_id, data, 10U, NULL) == 0) {
        damiao_motor_state_process_frame(&damiao_test_motor, can_id, data);
        if (can_id == damiao_test_motor.feedback_id) {
          received = true;
          break;
        }
      }
    }
    if (!received || !damiao_test_feedback_safe(target)) {
      return false;
    }
    damiao_test_telemetry(phase, target);

    uint32_t elapsed = HAL_GetTick() - cycle_start;
    if (elapsed < DAMIAO_TEST_PERIOD_MS) {
      osDelay(DAMIAO_TEST_PERIOD_MS - elapsed);
    }
  }
  return true;
}

static bool damiao_test_hold(float phase, float target, uint32_t duration_ms)
{
  uint8_t command[DAMIAO_DLC];
  uint32_t start = HAL_GetTick();
  damiao_encode_mit_cmd(target, 0.0f, 0.0f, DAMIAO_TEST_KP, DAMIAO_TEST_KD,
                        &damiao_test_limits, command);
  while ((uint32_t)(HAL_GetTick() - start) < duration_ms) {
    if (damiao_test_can_send(DAMIAO_TEST_MOTOR_ID, command, NULL) != 0) {
      return false;
    }
    bool received = false;
    uint32_t feedback_start = HAL_GetTick();
    while ((uint32_t)(HAL_GetTick() - feedback_start) <
           DAMIAO_TEST_FEEDBACK_LIMIT_MS) {
      uint16_t can_id;
      uint8_t data[DAMIAO_DLC];
      if (damiao_test_can_recv(&can_id, data, 10U, NULL) == 0) {
        damiao_motor_state_process_frame(&damiao_test_motor, can_id, data);
        if (can_id == damiao_test_motor.feedback_id) {
          received = true;
          break;
        }
      }
    }
    if (!received || !damiao_test_feedback_safe(target)) {
      return false;
    }
    damiao_test_telemetry(phase, target);
    osDelay(DAMIAO_TEST_PERIOD_MS);
  }
  return true;
}

static bool damiao_test_wait_status(uint8_t expected_status,
                                    uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();
  while ((uint32_t)(HAL_GetTick() - start) < timeout_ms) {
    uint16_t can_id;
    uint8_t data[DAMIAO_DLC];
    if (damiao_test_can_recv(&can_id, data, 10U, NULL) == 0 &&
        can_id == damiao_test_motor.feedback_id) {
      damiao_motor_state_process_frame(&damiao_test_motor, can_id, data);
      if (damiao_test_motor.last_feedback.status_code == expected_status) {
        return true;
      }
    }
  }
  return false;
}

void StartDamiaoMotorTask(void *argument)
{
  (void)argument;
  uint8_t command[DAMIAO_DLC];
  uint16_t can_id;
  uint8_t data[DAMIAO_DLC];

  fdcan1_register_rx_task(xTaskGetCurrentTaskHandle());
  damiao_motor_state_init(&damiao_test_motor, DAMIAO_TEST_MOTOR_ID,
                          DAMIAO_TEST_MOTOR_ID + 0x10U, &damiao_test_limits);
  DamiaoModeSwitchCtx mode_ctx = {
    .motor_id = DAMIAO_TEST_MOTOR_ID,
    .send = damiao_test_can_send,
    .recv = damiao_test_can_recv,
    .sleep = damiao_test_sleep,
    .user_ctx = NULL,
    .limits = &damiao_test_limits
  };

  osDelay(1000U);
  (void)damiao_motor_disable(&damiao_test_motor, damiao_test_can_send, NULL);
  osDelay(50U);
  while (fdcan1_get_rx_data(&can_id, data) == DAMIAO_DLC) { }

  if (damiao_motor_request_feedback_state(&damiao_test_motor, &mode_ctx, 300U) !=
          DAMIAO_ERR_OK ||
      damiao_test_motor.last_feedback.status_code != DAMIAO_STATUS_DISABLED ||
      !isfinite(damiao_test_motor.last_feedback.pos) ||
      !isfinite(damiao_test_motor.last_feedback.vel) ||
      !isfinite(damiao_test_motor.last_feedback.torq) ||
      fabsf(damiao_test_motor.last_feedback.pos) > 12.5f ||
      fabsf(damiao_test_motor.last_feedback.vel) > 0.20f ||
      fabsf(damiao_test_motor.last_feedback.torq) > 1.0f) {
    damiao_test_disable_forever(-11.0f);
  }
  if (damiao_ensure_control_mode(&mode_ctx, DAMIAO_MODE_MIT, 1000U) !=
      DAMIAO_ERR_OK) {
    damiao_test_disable_forever(-12.0f);
  }

  uint32_t vbus_raw = 0U;
  if (damiao_read_register_u32(&mode_ctx, 60U, &vbus_raw, 300U) ==
      DAMIAO_ERR_OK) {
    memcpy((void *)&damiao_test_vbus, &vbus_raw, sizeof(vbus_raw));
  } else {
    damiao_test_vbus = -1.0f;
  }

  if (damiao_motor_disable(&damiao_test_motor, damiao_test_can_send, NULL) !=
      DAMIAO_ERR_OK) {
    damiao_test_disable_forever(-13.0f);
  }
  bool zeroed = false;
  for (uint32_t attempt = 0U; attempt < 5U && !zeroed; attempt++) {
    if (damiao_motor_set_zero_position(&damiao_test_motor,
                                       damiao_test_can_send,
                                       damiao_test_sleep, NULL) !=
        DAMIAO_ERR_OK) {
      break;
    }
    osDelay(50U);
    if (damiao_motor_request_feedback_state(&damiao_test_motor, &mode_ctx,
                                            300U) == DAMIAO_ERR_OK &&
        damiao_test_motor.last_feedback.status_code == DAMIAO_STATUS_DISABLED &&
        fabsf(damiao_test_motor.last_feedback.pos) <= 0.05f) {
      zeroed = true;
    }
  }
  if (!zeroed) {
    damiao_test_disable_forever(-13.0f);
  }
  damiao_test_telemetry(1.0f, 0.0f);

  damiao_encode_mit_cmd(0.0f, 0.0f, 0.0f, 0.0f, 0.0f,
                        &damiao_test_limits, command);
  if (damiao_test_can_send(DAMIAO_TEST_MOTOR_ID, command, NULL) != 0) {
    damiao_test_disable_forever(-14.0f);
  }
  bool enabled = false;
  for (uint32_t attempt = 0U; attempt < 5U && !enabled; attempt++) {
    if (damiao_motor_enable(&damiao_test_motor, damiao_test_can_send, NULL) !=
        DAMIAO_ERR_OK) {
      break;
    }
    osDelay(50U);
    if (damiao_motor_request_feedback_state(&damiao_test_motor, &mode_ctx,
                                            300U) == DAMIAO_ERR_OK &&
        damiao_test_motor.last_feedback.status_code == DAMIAO_STATUS_ENABLED) {
      enabled = true;
    }
  }
  if (!enabled) {
    damiao_test_disable_forever(-15.0f);
  }
  damiao_test_telemetry(2.0f, 0.0f);

  if (!damiao_test_hold(2.0f, 0.0f, 500U)) {
    damiao_test_disable_forever(-16.0f);
  }
  if (!damiao_test_run_ramp(3.0f, 0.0f, DAMIAO_TEST_ROTATION_RAD)) {
    damiao_test_disable_forever(-17.0f);
  }
  if (!damiao_test_hold(4.0f, DAMIAO_TEST_ROTATION_RAD, 500U)) {
    damiao_test_disable_forever(-18.0f);
  }
  if (!damiao_test_run_ramp(5.0f, DAMIAO_TEST_ROTATION_RAD, 0.0f)) {
    damiao_test_disable_forever(-19.0f);
  }
  if (!damiao_test_hold(6.0f, 0.0f, 2000U) ||
      fabsf(damiao_test_motor.last_feedback.pos) > 0.05f) {
    damiao_test_disable_forever(-20.0f);
  }

  bool disabled = false;
  for (uint32_t attempt = 0U; attempt < 5U && !disabled; attempt++) {
    while (fdcan1_get_rx_data(&can_id, data) == DAMIAO_DLC) { }
    if (damiao_motor_disable(&damiao_test_motor, damiao_test_can_send, NULL) !=
        DAMIAO_ERR_OK) {
      break;
    }
    disabled = damiao_test_wait_status(DAMIAO_STATUS_DISABLED, 200U);
  }
  if (!disabled) {
    damiao_test_disable_forever(-21.0f);
  }
  damiao_test_disable_forever(7.0f);
}
//
// void StartCanDemoTask(void *argument)
// {
//   uint8_t tx_data[8] = {0};
//   uint32_t counter = 0;
//
//   for(;;)
//   {
//     tx_data[0] = (counter >> 24) & 0xFF;
//     tx_data[1] = (counter >> 16) & 0xFF;
//     tx_data[2] = (counter >> 8) & 0xFF;
//     tx_data[3] = counter & 0xFF;
//     tx_data[4] = 0xAA;
//     tx_data[5] = 0xBB;
//     tx_data[6] = 0xCC;
//     tx_data[7] = 0xDD;
//
//     fdcanx_send_data(&hfdcan1, 0x100, tx_data, 8);
//     counter++;
//     osDelay(100);
//   }
// }

/**
  * @brief  CAN2 接收任务 - 接收CAN2数据并通过vofa发送
  *         使用TaskNotify等待中断通知，收到后通过vofa输出
  */
// void StartCan2RxTask(void *argument)
// {
//   /* 注册当前任务句柄到FDCAN2接收回调 */
//   fdcan2_register_rx_task(xTaskGetCurrentTaskHandle());
//
//   uint16_t rx_id = 0;
//   uint8_t rx_buf[8] = {0};
//   uint8_t rx_len = 0;
//
//   for(;;)
//   {
//     /* 阻塞等待FDCAN2接收中断通知 */
//     ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
//
//     /* 读取接收数据 */
//     rx_len = fdcan2_get_rx_data(&rx_id, rx_buf);
//     if(rx_len > 0)
//     {
//       /* 通过vofa发送: ch0=ID, ch1-ch4=数据前4字节作为float */
//       float id_float = (float)rx_id;
//       float d0 = (float)rx_buf[0];
//       float d1 = (float)rx_buf[1];
//       float d2 = (float)rx_buf[2];
//       float d3 = (float)rx_buf[3];
//
//       vofa_send_data(0, id_float);
//       vofa_send_data(1, d0);
//       vofa_send_data(2, d1);
//       vofa_send_data(3, d2);
//       vofa_send_data(4, d3);
//       vofa_sendframetail();
//     }
//   }
// }

/**
  * @brief  Damiao 电机控制任务 - 已注释，仅保留 micro-ROS 功能
  */
// #define DAMIAO_MOTOR_ID     0x01
// #define DAMIAO_MOVE_DEG     360.0f
// #define DAMIAO_MOVE_RAD     (DAMIAO_MOVE_DEG * 3.14159265f / 180.0f)
//
// /* MIT 控制参数 */
// #define MIT_KP              10.0f
// #define MIT_KD              2.0f
// #define MIT_TAU_FF          0 /* 前馈力矩，补偿负载 */
//
// /* CAN 收发回调函数 */
// static int damiao_can_send(uint16_t can_id, const uint8_t *data, void *ctx)
// {
//   (void)ctx;
//   return fdcanx_send_data(&hfdcan1, can_id, (uint8_t *)data, DAMIAO_DLC) == 0 ? 0 : -1;
// }
//
// static int damiao_can_recv(uint16_t *can_id_out, uint8_t *data,
//                            uint32_t timeout_ms, void *ctx)
// {
//   (void)ctx;
//   /* 使用 TaskNotify 等待接收 */
//   if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(timeout_ms)) > 0) {
//     uint8_t len = fdcan1_get_rx_data(can_id_out, data);
//     return len > 0 ? 0 : -1;
//   }
//   return -1;
// }
//
// static void damiao_sleep(uint32_t ms, void *ctx)
// {
//   (void)ctx;
//   osDelay(ms);
// }
//
// /* 电机限制参数 */
// static const DamiaoLimits damiao_limits = {
//   .p_min = -12.5f,
//   .p_max = 12.5f,
//   .v_min = -30.0f,
//   .v_max = 30.0f,
//   .t_min = -5.0f,
//   .t_max = 5.0f
// };
//
// /* 电机状态 */
// static DamiaoMotorState motor_state;
//
// /* 模式切换上下文 */
// static DamiaoModeSwitchCtx mode_ctx;
//
// void StartDamiaoMotorTask(void *argument)
// {
//   uint8_t tx_data[8] = {0};
//   int rc;
//   uint32_t loop_count = 0;
//
//   /* 注册 FDCAN1 接收任务 */
//   fdcan1_register_rx_task(xTaskGetCurrentTaskHandle());
//
//   /* 初始化电机状态 - feedback_id = motor_id + 0x10 */
//   damiao_motor_state_init(&motor_state, DAMIAO_MOTOR_ID, DAMIAO_MOTOR_ID + 0x10, &damiao_limits);
//
//   /* 初始化模式切换上下文 */
//   mode_ctx.motor_id = DAMIAO_MOTOR_ID;
//   mode_ctx.send = damiao_can_send;
//   mode_ctx.recv = damiao_can_recv;
//   mode_ctx.sleep = damiao_sleep;
//   mode_ctx.user_ctx = NULL;
//   mode_ctx.limits = &damiao_limits;
//
//   /* 等待系统稳定 */
//   osDelay(1000);
//
//   /* 1. 启动电机 */
//   rc = damiao_motor_enable(&motor_state, damiao_can_send, NULL);
//   if (rc != DAMIAO_ERR_OK) {
//     /* 调试: enable 失败 */
//     // vofa_send_data(0, -1.0f);
//     // vofa_send_data(1, (float)rc);
//     // vofa_sendframetail();
//     osDelay(1000);
//   }
//   osDelay(500);  /* 等待电机启动 */
//
//   /* 2. 设置零点 */
//   rc = damiao_motor_set_zero_position(&motor_state, damiao_can_send, damiao_sleep, NULL);
//   if (rc != DAMIAO_ERR_OK) {
//     /* 调试: set_zero 失败 */
//     // vofa_send_data(0, -2.0f);
//     // vofa_send_data(1, (float)rc);
//     // vofa_sendframetail();
//     osDelay(1000);
//   }
//   osDelay(100);
//
//   /* 3. 切换到 MIT 模式 */
//   {
//     uint8_t cmd[8];
//
//     /* 尝试写 CTRL_MODE 寄存器 (RID=10) 切换到 MIT 模式 */
//     damiao_encode_register_write_cmd(DAMIAO_MOTOR_ID, 10, 1, cmd);
//     fdcanx_send_data(&hfdcan1, damiao_get_register_can_id(), cmd, DAMIAO_DLC);
//     osDelay(100);
//
//     /* 发送 clear channels 命令 - 清除所有通道 */
//     /* VEL 通道 */
//     damiao_encode_vel_cmd(0.0f, cmd);
//     fdcanx_send_data(&hfdcan1, damiao_get_vel_can_id(DAMIAO_MOTOR_ID), cmd, DAMIAO_DLC);
//     osDelay(20);
//
//     /* POS_VEL 通道 */
//     damiao_encode_pos_vel_cmd(0.0f, 0.0f, cmd);
//     fdcanx_send_data(&hfdcan1, damiao_get_pos_vel_can_id(DAMIAO_MOTOR_ID), cmd, DAMIAO_DLC);
//     osDelay(20);
//
//     /* FORCE_POS 通道 */
//     damiao_encode_force_pos_cmd(0.0f, 0.0f, 0.0f, cmd);
//     fdcanx_send_data(&hfdcan1, damiao_get_force_pos_can_id(DAMIAO_MOTOR_ID), cmd, DAMIAO_DLC);
//     osDelay(20);
//
//     /* MIT 通道 - 初始位置 0 */
//     damiao_encode_mit_cmd(0.0f, 0.0f, 0.0f, 0.0f, 0.0f, &damiao_limits, tx_data);
//     fdcanx_send_data(&hfdcan1, damiao_get_mit_can_id(DAMIAO_MOTOR_ID), tx_data, DAMIAO_DLC);
//     osDelay(100);
//   }
//
//   for(uint32_t i = 0; i < 10; i++)
//   {
//     loop_count++;
//
//     /* 5. MIT控制移动30度 */
//     damiao_encode_mit_cmd(DAMIAO_MOVE_RAD, 0.0f, MIT_TAU_FF, MIT_KP, MIT_KD, &damiao_limits, tx_data);
//     fdcanx_send_data(&hfdcan1, damiao_get_mit_can_id(DAMIAO_MOTOR_ID), tx_data, DAMIAO_DLC);
//
//     /* 等待电机移动并收集反馈 */
//     for (int i = 0; i < 20; i++) {
//       /* 持续发送 MIT 命令保持控制 */
//       fdcanx_send_data(&hfdcan1, damiao_get_mit_can_id(DAMIAO_MOTOR_ID), tx_data, DAMIAO_DLC);
//
//       /* 等待电机主动反馈 - 反馈CAN ID = motor_id + 0x10 */
//       if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) > 0) {
//         uint16_t recv_id;
//         uint8_t recv_data[8];
//         uint8_t len = fdcan1_get_rx_data(&recv_id, recv_data);
//         if (len > 0 && recv_id == (DAMIAO_MOTOR_ID + 0x10)) {
//           /* 解析反馈数据 */
//           damiao_decode_sensor_feedback(recv_data, &damiao_limits, &motor_state.last_feedback);
//           motor_state.has_feedback = true;
//         }
//       }
//       osDelay(50);
//     }
//
//     /* 调试: 显示当前状态（vofa 已禁用） */
//     // vofa_send_data(0, (float)loop_count);    /* 循环计数 */
//     // vofa_send_data(1, DAMIAO_MOVE_RAD);     /* 目标位置 */
//     // vofa_send_data(2, motor_state.last_feedback.pos);  /* 实际位置 */
//     // vofa_send_data(3, motor_state.last_feedback.vel);  /* 实际速度 */
//     // vofa_send_data(4, motor_state.last_feedback.torq); /* 实际力矩 */
//     // vofa_sendframetail();
//
//     osDelay(1000);  /* 保持剩余时间 */
//
//     /* 6. 归零 - MIT控制回到0度 */
//     damiao_encode_mit_cmd(0.0f, 0.0f, 0.0f, MIT_KP, MIT_KD, &damiao_limits, tx_data);
//     for (int i = 0; i < 40; i++) {
//       fdcanx_send_data(&hfdcan1, damiao_get_mit_can_id(DAMIAO_MOTOR_ID), tx_data, DAMIAO_DLC);
//       osDelay(50);
//     }
//   }
//
//   /* 10次循环后停止电机 */
//   damiao_motor_disable(&motor_state, damiao_can_send, NULL);
// }

static rcl_publisher_t joint_state_publisher;
static rcl_publisher_t status_publisher;
static rcl_publisher_t motor_control_publisher;
static microros_stm32h723_bridge__msg__MotorControlStatus motor_control_message;
static microros_stm32h723_bridge__msg__JointCommandV2 command_v2_message;
static microros_stm32h723_bridge__srv__MotorControl_Request motor_control_request;
static microros_stm32h723_bridge__srv__MotorControl_Response motor_control_response;
#if !MOTOR_BENCH_JOINT7_POSVEL
_Static_assert(RMW_UXRCE_MAX_SERVICES >= 2, "regenerate micro-ROS with two services");
static microros_stm32h723_bridge__srv__ReadMotorParameters_Request parameter_request;
static microros_stm32h723_bridge__srv__ReadMotorParameters_Response parameter_response;
_Static_assert(sizeof(parameter_response.register_ids) == MOTOR_PARAMETER_COUNT &&
               sizeof(parameter_response.results) == MOTOR_PARAMETER_COUNT &&
               sizeof(parameter_response.raw_values) == MOTOR_PARAMETER_COUNT * sizeof(uint32_t),
               "ReadMotorParameters payload mismatch");
#endif
static uint32_t last_control_publish_ms;
static rcl_publisher_t zero_state_publisher;
static rcl_publisher_t zero_status_publisher;
static rcl_publisher_t microros_diagnostics_publisher;
#if MOTOR_COMPACT_FEEDBACK
static microros_stm32h723_bridge__msg__CompactJointState joint_state_message;
static uint32_t feedback_sequence;  /* Across XRCE sessions within one boot. */
#else
static sensor_msgs__msg__JointState joint_state_message;
#endif
static sensor_msgs__msg__JointState zero_state_message;
static microros_stm32h723_bridge__msg__HardwareStatus status_message;
static microros_stm32h723_bridge__msg__JointCommand command_message;
static microros_stm32h723_bridge__msg__JointCommandMasked command_masked_message;
static std_msgs__msg__UInt32 zero_get_message;
static std_msgs__msg__UInt32 zero_set_message;
static std_msgs__msg__UInt32MultiArray zero_status_message;
static std_msgs__msg__UInt32MultiArray microros_diagnostics_message;
static uint32_t published_zero_sequence = UINT32_MAX;
static uint32_t published_zero_signature = UINT32_MAX;
static uint32_t last_zero_publish_ms;
static uint32_t last_diagnostics_publish_ms;
#if MOTOR_BENCH_JOINT7_POSVEL
/* Six normal plus five bench publishers; fail at build time rather than
 * reconnect forever with an undersized micro-ROS static entity pool. */
_Static_assert(RMW_UXRCE_MAX_PUBLISHERS >= 11, "bench requires 11 micro-ROS publishers");
_Static_assert(MOTOR_BENCH_ROS_STARTUP_MAX_WORDS <= MOTOR_BENCH_ROS_TRACE_MAX_WORDS,
               "startup and tail trace share their serialization buffer");
static rcl_publisher_t bench_snapshot_publisher;
static rcl_publisher_t bench_startup_publisher;
static std_msgs__msg__UInt32MultiArray bench_startup_message;
static rcl_publisher_t bench_trace_publisher;
static rcl_publisher_t bench_calibration_publisher;
static std_msgs__msg__UInt32MultiArray bench_calibration_message;
static uint32_t bench_calibration_words[MOTOR_BENCH_ROS_CALIBRATION_WORDS];
static rcl_publisher_t bench_profile_publisher;
static std_msgs__msg__UInt32MultiArray bench_profile_request_message;
static std_msgs__msg__UInt32MultiArray bench_profile_status_message;
static uint32_t bench_profile_request_words[MOTOR_BENCH_PROFILE_REQUEST_WORDS];
static uint32_t bench_profile_status_words[MOTOR_BENCH_PROFILE_STATUS_WORDS];
static std_msgs__msg__UInt32MultiArray bench_snapshot_message;
static std_msgs__msg__UInt32MultiArray bench_trace_message;
static uint32_t bench_snapshot_words[MOTOR_BENCH_ROS_SNAPSHOT_WORDS];
static uint32_t bench_trace_words[MOTOR_BENCH_ROS_TRACE_MAX_WORDS];
static uint32_t last_bench_snapshot_ms;
static uint32_t last_bench_poll_ms;
static uint32_t last_bench_trace_ms;
static uint32_t bench_trace_sequence;
static uint32_t bench_startup_sequence;
static bool bench_publish_startup_next;
#endif

enum {
  MICROROS_EXIT_NONE = 0U,
  MICROROS_EXIT_SPIN_ERROR = 1U,
  MICROROS_EXIT_PING_FAILURES = 2U,
  MICROROS_EXIT_INIT_FAILURE = 3U
};

#define MICROROS_PING_TIMEOUT_MS 20U
#define MICROROS_FAILURE_LIMIT 3U

typedef struct {
  uint32_t session_generation;
  uint32_t last_exit_reason;
  uint32_t last_spin_return_code;
  uint32_t last_ping_return_code;
  uint32_t consecutive_ping_failures;
  uint32_t consecutive_spin_failures;
  uint32_t spin_failure_count;
  uint32_t ping_failure_count;
  uint32_t publish_failure_count;
  uint32_t joint_state_publish_count;
  uint32_t last_joint_state_publish_ms;
  uint32_t max_joint_state_publish_gap_ms;
} MicrorosDiagnostics;

static MicrorosClockSync microros_clock;

static uint64_t microros_monotonic_ms(void)
{
  TimeOut_t now = {0};
  vTaskSetTimeOutState(&now);
  uint64_t ticks = ((uint64_t)now.xOverflowCount << (sizeof(TickType_t) * 8U)) + now.xTimeOnEntering;
  return ticks * 1000ULL / configTICK_RATE_HZ;
}

static void microros_sync_clock(void)
{
  uint64_t begin = microros_monotonic_ms();
  MT_START(sync_start);
  rmw_ret_t result = rmw_uros_sync_session(10);
  MT_END(MT_SYNC_WORK, sync_start);
  MT_LOG(MT_SYNC, 0U, result, microros_clock.generation);
  uint64_t end = microros_monotonic_ms();
  bool success = result == RMW_RET_OK && rmw_uros_epoch_synchronized();
  microros_clock_sample(&microros_clock, end,
                       success ? rmw_uros_epoch_millis() : 0,
                       success, (uint32_t)(end - begin));
}

static MicrorosDiagnostics microros_diagnostics;
static const char *const joint_names[MOTOR_BRIDGE_JOINT_COUNT] = {
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6",
  "gripper_finger_left_joint"
};

static void joint_command_callback(const void *message)
{
  const microros_stm32h723_bridge__msg__JointCommand *ros_command = message;
  MT_START(dispatch);
  MT_LOG(MT_CALLBACK, ros_command->sequence, 1U, ros_command->mode);
  MotorBridgeCommand command = {0};
  command.sequence = ros_command->sequence;
  command.mode = ros_command->mode;
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
    command.position[i] = ros_command->position[i];
    command.velocity[i] = ros_command->velocity[i];
    command.kp[i] = ros_command->kp[i];
    command.kd[i] = ros_command->kd[i];
    command.effort[i] = ros_command->effort[i];
  }
  if (motor_bridge_accept_command(&command, HAL_GetTick()) && command.mode == MOTOR_MODE_DISABLE) {
    wake_for_stop();
  }
  MT_END(MT_DISPATCH, dispatch);
}

static void joint_command_masked_callback(const void *message)
{
  const microros_stm32h723_bridge__msg__JointCommandMasked *ros_command = message;
  MT_START(dispatch);
  MT_LOG(MT_CALLBACK, ros_command->sequence, 2U, ros_command->mode);
  MotorBridgeCommand command = {0};
  command.sequence = ros_command->sequence;
  command.mode = ros_command->mode;
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
    command.position[i] = ros_command->position[i];
    command.velocity[i] = ros_command->velocity[i];
    command.kp[i] = ros_command->kp[i];
    command.kd[i] = ros_command->kd[i];
    command.effort[i] = ros_command->effort[i];
  }
  if (motor_bridge_accept_masked_command(&command, ros_command->active_joint_mask, HAL_GetTick()) &&
      command.mode == MOTOR_MODE_DISABLE) wake_for_stop();
  MT_END(MT_DISPATCH, dispatch);
}

static void joint_command_v2_callback(const void *message)
{
  const microros_stm32h723_bridge__msg__JointCommandV2 *input = message;
  MT_START(dispatch);
  MT_LOG(MT_CALLBACK, input->sequence, 3U, input->mode);
  MotorCommandV2 command = {0};
  command.boot_id = input->boot_id;
  command.control_epoch = input->control_epoch;
  command.source_id = input->source_id;
  command.lease_id = input->lease_id;
  command.sequence = input->sequence;
  command.mode = input->mode;
  command.control_mode = input->control_mode;
  command.active_joint_mask = input->active_joint_mask;
  memcpy(command.position, input->position, sizeof(command.position));
  memcpy(command.velocity_limit, input->velocity_limit, sizeof(command.velocity_limit));
  (void)motor_bridge_accept_command_v2(&command, HAL_GetTick());
  MT_END(MT_DISPATCH, dispatch);
}

#if !MOTOR_BENCH_JOINT7_POSVEL
static void parameter_callback(const void *request, void *response)
{
  const microros_stm32h723_bridge__srv__ReadMotorParameters_Request *input = request;
  microros_stm32h723_bridge__srv__ReadMotorParameters_Response *output = response;
  MotorParameterQuery query = {input->snapshot_id, input->boot_id, input->control_epoch,
                               input->command_sequence, input->page};
  MotorParameterPage page;
  output->state = motor_bridge_read_parameters(&query, &page, HAL_GetTick());
  output->snapshot_id = query.snapshot_id;
  output->boot_id = query.boot_id;
  output->control_epoch = query.control_epoch;
  output->command_sequence = query.command_sequence;
  output->page = query.page;
  output->duration_ms = page.duration_ms;
  memcpy(output->register_ids, page.register_ids, sizeof(page.register_ids));
  memcpy(output->results, page.results, sizeof(page.results));
  memcpy(output->raw_values, page.raw_values, sizeof(page.raw_values));
}
#endif

static void motor_control_callback(const void *request, void *response)
{
  const microros_stm32h723_bridge__srv__MotorControl_Request *input = request;
  microros_stm32h723_bridge__srv__MotorControl_Response *output = response;
  MT_START(service_start);
  MotorControlRequest command = {0};
  command.action = input->action;
  command.operation_id = input->operation_id;
  command.boot_id = input->boot_id;
  command.expected_control_epoch = input->expected_control_epoch;
  command.source_id = input->source_id;
  command.active_joint_mask = input->active_joint_mask;
  command.control_mode = input->control_mode;
  command.lease_id = input->lease_id;
  command.disable_sequence = input->disable_sequence;
  MotorControlResponse result = motor_bridge_control_request(&command, HAL_GetTick());
  if (result.accepted) wake_for_stop();
  output->accepted = result.accepted;
  output->error_code = result.error_code;
  output->control_epoch = result.control_epoch;
  output->lease_id = result.lease_id;
  output->operation_id = result.operation_id;
  MT_END(MT_SERVICE_WORK, service_start);
  MT_LOG(MT_SERVICE, input->operation_id, input->action, result.error_code);
}

static void publish_motor_control_status(void)
{
  MotorControlSnapshot snapshot;
  motor_bridge_get_control_snapshot(&snapshot);
  MotorControlV2 *control = &snapshot.control;
  motor_control_message.header.stamp = status_message.header.stamp;
  motor_control_message.protocol_version = 4; /* Adds JointCommandMasked; status wire layout unchanged. */
  motor_control_message.boot_id = control->boot_id;
  motor_control_message.control_epoch = control->control_epoch;
  motor_control_message.owner_source_id = control->owner_source_id;
  motor_control_message.lease_id = control->lease_id;
  motor_control_message.selected_joint_mask = control->selected_joint_mask;
  motor_control_message.enabled_joint_mask = snapshot.enabled_joint_mask;
  motor_control_message.disabled_verified = snapshot.disabled_verified;
  motor_control_message.verified_joint_mask = control->verified_joint_mask;
  motor_control_message.pos_vel_supported_mask = control->pos_vel_supported_mask;
  memcpy(motor_control_message.control_modes, control->control_modes, sizeof(control->control_modes));
  memcpy(motor_control_message.velocity_limit_max, control->velocity_limit_max, sizeof(control->velocity_limit_max));
  memcpy(motor_control_message.position_min, control->position_min, sizeof(control->position_min));
  memcpy(motor_control_message.position_max, control->position_max, sizeof(control->position_max));
  motor_control_message.switching = control->switching;
  motor_control_message.operation_id = control->operation_id;
  motor_control_message.operation_state = control->operation_state;
  motor_control_message.last_command_sequence = snapshot.last_command_sequence;
  motor_control_message.mode = snapshot.mode;
  motor_control_message.fault_code = snapshot.fault_code;
  motor_control_message.error_code = control->error_code;
  motor_control_message.rejected_sequence = control->rejected_sequence;
  motor_control_message.reject_code = control->reject_code;
  if (rcl_publish(&motor_control_publisher, &motor_control_message, NULL) != RCL_RET_OK)
    microros_diagnostics.publish_failure_count++;
}

static void zero_get_callback(const void *message)
{
  const std_msgs__msg__UInt32 *request = message;
  (void)motor_bridge_request_zero_position(MOTOR_ZERO_OPERATION_GET,
                                           request->data);
}

static void zero_set_callback(const void *message)
{
  const std_msgs__msg__UInt32 *request = message;
  (void)motor_bridge_request_zero_position(MOTOR_ZERO_OPERATION_SET,
                                           request->data);
}

#if MOTOR_BENCH_JOINT7_POSVEL
static void bench_profile_callback(const void *message)
{
  const std_msgs__msg__UInt32MultiArray *input = message;
  MotorBenchProfileRequest request;
  if (input->layout.dim.size != 0U || input->layout.data_offset != 0U) return;
  if (motor_bench_profile_decode_request(input->data.data, input->data.size, &request))
    (void)motor_bridge_bench_profile_request(&request, HAL_GetTick());
}

/* Low-priority ROS task only. Nothing is serialized/published in control/ISR
 * paths. Export only after verified output-off, so tracing adds no motion USB
 * load and cannot hold up the stop proof. Frozen pages repeat for late readers. */
static void publish_bench_diagnostics(uint32_t now_ms)
{
  if ((uint32_t)(now_ms - last_bench_poll_ms) < 50U) return;
  last_bench_poll_ms = now_ms;
  MotorControlSnapshot control;
  motor_bridge_get_control_snapshot(&control);
  if (!control.disabled_verified || control.mode != MOTOR_MODE_DISABLE ||
      control.enabled_joint_mask != 0U || control.control.switching ||
      control.control.lease_id != 0U || control.control.boot_id == 0U) return;

  MotorBenchProfileStatus profile;
  motor_bridge_get_bench_profile_status(&profile);
  size_t profile_words = motor_bench_profile_encode_status(bench_profile_status_words,
    MOTOR_BENCH_PROFILE_STATUS_WORDS, &profile, now_ms);
  if (profile_words != 0U) {
    bench_profile_status_message.data.size = profile_words;
    if (rcl_publish(&bench_profile_publisher, &bench_profile_status_message,
                    NULL) != RCL_RET_OK) microros_diagnostics.publish_failure_count++;
  }

  MotorBenchSnapshot bench;
  motor_bridge_get_bench_snapshot(&bench);
  if (!bench.admission.complete || !bench.loop.complete) return;
  if ((uint32_t)(now_ms - last_bench_snapshot_ms) >= 1000U) {
    const MotorBenchRuntimeDiagnostics runtime = {
      (uint32_t)xPortGetFreeHeapSize(),
      (uint32_t)xPortGetMinimumEverFreeHeapSize(),
      (uint32_t)uxTaskGetStackHighWaterMark(NULL),
      fdcan1_get_rx_overflow_count()
    };
    size_t words = motor_bench_ros_encode_snapshot(bench_snapshot_words,
      MOTOR_BENCH_ROS_SNAPSHOT_WORDS, control.control.boot_id, now_ms,
      &bench.admission, &bench.loop, &bench.trace, &runtime);
    if (words != 0U) {
      bench_snapshot_message.data.size = words;
      if (rcl_publish(&bench_snapshot_publisher, &bench_snapshot_message,
                      NULL) != RCL_RET_OK) microros_diagnostics.publish_failure_count++;
    }
    if (bench.calibration.complete) {
      size_t calibration_words = motor_bench_ros_encode_calibration(bench_calibration_words,
        MOTOR_BENCH_ROS_CALIBRATION_WORDS, control.control.boot_id, now_ms, &bench.calibration);
      if (calibration_words != 0U) {
        bench_calibration_message.data.size = calibration_words;
        if (rcl_publish(&bench_calibration_publisher, &bench_calibration_message,
                        NULL) != RCL_RET_OK) microros_diagnostics.publish_failure_count++;
      }
    }
    last_bench_snapshot_ms = now_ms;
  }
  if ((uint32_t)(now_ms - last_bench_trace_ms) < 50U) return;
  MotorBenchTraceRecord records[MOTOR_BENCH_TRACE_PAGE_MAX];
  MotorBenchStartupPage startup_page;
  (void)motor_bridge_copy_bench_startup_trace(bench_startup_sequence,
      records, MOTOR_BENCH_TRACE_PAGE_MAX, &startup_page);
  bool startup_ready = startup_page.meta.frozen && startup_page.meta.count != 0U;
  /* One page per 50 ms across both topics; when both are ready each gets
   * 10 Hz. rcl_publish serializes synchronously, so the backing words can be
   * reused without a second static payload allocation. */
  if (startup_ready && (bench_publish_startup_next || !bench.trace.frozen)) {
    size_t words = motor_bench_ros_encode_startup(bench_trace_words,
      MOTOR_BENCH_ROS_TRACE_MAX_WORDS, control.control.boot_id, now_ms,
      &startup_page, records);
    if (words != 0U) {
      bench_startup_message.data.size = words;
      if (rcl_publish(&bench_startup_publisher, &bench_startup_message,
                      NULL) == RCL_RET_OK) {
        bench_startup_sequence = startup_page.first_sequence + startup_page.count;
        if (bench_startup_sequence == startup_page.meta.count) bench_startup_sequence = 0U;
      } else microros_diagnostics.publish_failure_count++;
    }
    bench_publish_startup_next = false;
    last_bench_trace_ms = now_ms;
  } else if (bench.trace.frozen) {
    MotorBenchTracePage page;
    (void)motor_bridge_copy_bench_trace(bench_trace_sequence, records,
                                      MOTOR_BENCH_TRACE_PAGE_MAX, &page);
    size_t words = motor_bench_ros_encode_trace(bench_trace_words,
      MOTOR_BENCH_ROS_TRACE_MAX_WORDS, control.control.boot_id, now_ms,
      &page, records);
    if (words != 0U) {
      bench_trace_message.data.size = words;
      if (rcl_publish(&bench_trace_publisher, &bench_trace_message,
                      NULL) == RCL_RET_OK) {
        bench_trace_sequence = page.first_sequence + page.count;
        if (bench_trace_sequence == page.meta.next_sequence)
          bench_trace_sequence = page.meta.first_sequence;
      } else microros_diagnostics.publish_failure_count++;
    }
    bench_publish_startup_next = true;
    last_bench_trace_ms = now_ms;
  }
}
#endif

static void publish_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
  (void)last_call_time;
  if (timer == NULL) {
    return;
  }

  MT_START(publish_start);
  MotorBridgeSnapshot snapshot;
  MotorBridgeZeroSnapshot zero_snapshot;
  motor_bridge_get_snapshot(&snapshot);
  MT_LOG(MT_SNAPSHOT, snapshot.last_command_sequence, snapshot.mode, snapshot.active_joint_mask);
  motor_bridge_get_zero_snapshot(&zero_snapshot);
  status_message.last_command_sequence = snapshot.last_command_sequence;
  status_message.mode = snapshot.mode;
  status_message.active_joint_mask = snapshot.active_joint_mask;
  status_message.fault_code = snapshot.fault_code;

  int64_t epoch_ms = microros_clock_stamp(&microros_clock, microros_monotonic_ms());
  status_message.header.stamp.sec = 0;
  status_message.header.stamp.nanosec = 0;
  zero_state_message.header.stamp.sec = 0;
  zero_state_message.header.stamp.nanosec = 0;
  if (epoch_ms > 0) {
    int32_t sec = (int32_t)(epoch_ms / 1000LL);
    uint32_t nanosec = (uint32_t)((epoch_ms % 1000LL) * 1000000LL);
    status_message.header.stamp.sec = sec;
    status_message.header.stamp.nanosec = nanosec;
    zero_state_message.header.stamp.sec = sec;
    zero_state_message.header.stamp.nanosec = nanosec;
  }

#if MOTOR_COMPACT_FEEDBACK
  if (++feedback_sequence == 0U) ++feedback_sequence;
  joint_state_message.stamp = status_message.header.stamp;
  joint_state_message.format_version =
      microros_stm32h723_bridge__msg__CompactJointState__FORMAT_VERSION;
  joint_state_message.boot_id = snapshot.boot_id;
  joint_state_message.control_epoch = snapshot.control_epoch;
  joint_state_message.sequence = feedback_sequence;
  joint_state_message.last_command_sequence = snapshot.last_command_sequence;
  joint_state_message.clock_generation = microros_clock.generation;
  joint_state_message.valid_joint_mask = snapshot.valid_joint_mask;
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
    joint_state_message.age_ms[i] = snapshot.age_ms[i];
    joint_state_message.position[i] = snapshot.position[i];
    joint_state_message.velocity[i] = snapshot.velocity[i];
    joint_state_message.effort[i] = snapshot.effort[i];
  }
#else
  joint_state_message.header.stamp = status_message.header.stamp;
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; ++i) {
    joint_state_message.position.data[i] = snapshot.position[i];
    joint_state_message.velocity.data[i] = snapshot.velocity[i];
    joint_state_message.effort.data[i] = snapshot.effort[i];
  }
#endif

  /* Publish failures do not override the local command watchdog. */
  if (rcl_publish(&joint_state_publisher, &joint_state_message, NULL) !=
      RCL_RET_OK) {
    microros_diagnostics.publish_failure_count++;
  } else {
    uint32_t publish_ms = HAL_GetTick();
    if (microros_diagnostics.last_joint_state_publish_ms != 0U) {
      uint32_t gap_ms = publish_ms -
        microros_diagnostics.last_joint_state_publish_ms;
      if (gap_ms > microros_diagnostics.max_joint_state_publish_gap_ms) {
        microros_diagnostics.max_joint_state_publish_gap_ms = gap_ms;
      }
    }
    microros_diagnostics.last_joint_state_publish_ms = publish_ms;
    microros_diagnostics.joint_state_publish_count++;
  }
  if (rcl_publish(&status_publisher, &status_message, NULL) !=
      RCL_RET_OK) microros_diagnostics.publish_failure_count++;

  bool other_slow_output = (uint32_t)(HAL_GetTick() - last_control_publish_ms) >= 50U;
  if (other_slow_output) {
    publish_motor_control_status();
    last_control_publish_ms = HAL_GetTick();
  }

  uint32_t zero_signature = ((uint32_t)zero_snapshot.busy << 31) |
      ((uint32_t)zero_snapshot.result_code << 24) |
      (zero_snapshot.success_mask << 8) | zero_snapshot.failure_mask;
  if (zero_snapshot.sequence != published_zero_sequence ||
      zero_signature != published_zero_signature ||
      (uint32_t)(HAL_GetTick() - last_zero_publish_ms) >= 500U) {
    other_slow_output = true;
    zero_status_message.data.data[0] = zero_snapshot.sequence;
    zero_status_message.data.data[1] = zero_snapshot.operation;
    zero_status_message.data.data[2] = zero_snapshot.requested_mask;
    zero_status_message.data.data[3] = zero_snapshot.success_mask;
    zero_status_message.data.data[4] = zero_snapshot.failure_mask;
    zero_status_message.data.data[5] = zero_snapshot.result_code;
    for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
      zero_state_message.position.data[i] = zero_snapshot.output_offset[i];
    }
    if (rcl_publish(&zero_status_publisher, &zero_status_message, NULL) !=
        RCL_RET_OK) {
      microros_diagnostics.publish_failure_count++;
      return;
    }
    if (!zero_snapshot.busy &&
        rcl_publish(&zero_state_publisher, &zero_state_message, NULL) !=
            RCL_RET_OK) {
      microros_diagnostics.publish_failure_count++;
      return;
    }
    published_zero_sequence = zero_snapshot.sequence;
    published_zero_signature = zero_signature;
    last_zero_publish_ms = HAL_GetTick();
  }

  if (microros_diagnostics_due(HAL_GetTick() - last_diagnostics_publish_ms, other_slow_output)) {
    microros_diagnostics_message.data.data[0] = 2U;
    microros_diagnostics_message.data.data[1] =
      microros_diagnostics.session_generation;
    microros_diagnostics_message.data.data[2] =
      microros_diagnostics.last_exit_reason;
    microros_diagnostics_message.data.data[3] =
      microros_diagnostics.last_spin_return_code;
    microros_diagnostics_message.data.data[4] =
      microros_diagnostics.last_ping_return_code;
    microros_diagnostics_message.data.data[5] =
      microros_diagnostics.consecutive_ping_failures;
    microros_diagnostics_message.data.data[6] =
      microros_diagnostics.consecutive_spin_failures;
    microros_diagnostics_message.data.data[7] =
      microros_diagnostics.spin_failure_count;
    microros_diagnostics_message.data.data[8] =
      microros_diagnostics.ping_failure_count;
    microros_diagnostics_message.data.data[9] =
      microros_diagnostics.publish_failure_count;
    microros_diagnostics_message.data.data[10] =
      microros_usb_rx_overflow_count();
    microros_diagnostics_message.data.data[11] =
      microros_usb_write_timeout_count();
    microros_diagnostics_message.data.data[12] =
      microros_diagnostics.joint_state_publish_count;
    microros_diagnostics_message.data.data[13] =
      microros_diagnostics.max_joint_state_publish_gap_ms;
    microros_diagnostics_message.data.data[14] =
      microros_usb_tx_overflow_count();
    microros_diagnostics_message.data.data[15] =
      microros_usb_tx_high_water_mark();
    uint64_t clock_now = microros_monotonic_ms();
    microros_diagnostics_message.data.data[16] = microros_clock_state(&microros_clock, clock_now);
    microros_diagnostics_message.data.data[17] = microros_clock_age(&microros_clock, clock_now);
    microros_diagnostics_message.data.data[18] = microros_clock.success_count;
    microros_diagnostics_message.data.data[19] = microros_clock.failure_count;
    microros_diagnostics_message.data.data[20] = microros_clock.duration_ms;
    microros_diagnostics_message.data.data[21] = microros_clock.max_duration_ms;
    microros_diagnostics_message.data.data[22] = microros_clock.generation;
    microros_diagnostics_message.data.data[23] = (uint32_t)microros_clock.correction_ms;
    if (rcl_publish(&microros_diagnostics_publisher,
                    &microros_diagnostics_message, NULL) != RCL_RET_OK) {
      microros_diagnostics.publish_failure_count++;
    }
    last_diagnostics_publish_ms = HAL_GetTick();
  }
#if MOTOR_BENCH_JOINT7_POSVEL
  publish_bench_diagnostics(HAL_GetTick());
#endif
  MT_END(MT_PUBLISH_WORK, publish_start);
  MT_LOG(MT_PUBLISH, snapshot.last_command_sequence,
         microros_diagnostics.joint_state_publish_count, microros_diagnostics.publish_failure_count);
}

static bool init_joint_feedback(void)
{
#if MOTOR_COMPACT_FEEDBACK
  _Static_assert(sizeof(joint_state_message.position) / sizeof(float) == MOTOR_BRIDGE_JOINT_COUNT,
                 "CompactJointState must match the motor protocol");
  return microros_stm32h723_bridge__msg__CompactJointState__init(&joint_state_message);
#else
  if (!sensor_msgs__msg__JointState__init(&joint_state_message) ||
      !rosidl_runtime_c__String__Sequence__init(
          &joint_state_message.name, MOTOR_BRIDGE_JOINT_COUNT) ||
      !rosidl_runtime_c__float64__Sequence__init(
          &joint_state_message.position, MOTOR_BRIDGE_JOINT_COUNT) ||
      !rosidl_runtime_c__float64__Sequence__init(
          &joint_state_message.velocity, MOTOR_BRIDGE_JOINT_COUNT) ||
      !rosidl_runtime_c__float64__Sequence__init(
          &joint_state_message.effort, MOTOR_BRIDGE_JOINT_COUNT)) {
    return false;
  }
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
    if (!rosidl_runtime_c__String__assign(
            &joint_state_message.name.data[i], joint_names[i])) return false;
  }
  return rosidl_runtime_c__String__assign(&joint_state_message.header.frame_id, "base_link");
#endif
}

static bool init_ros_messages(void)
{
#if MOTOR_BENCH_JOINT7_POSVEL
  if (!std_msgs__msg__UInt32MultiArray__init(&bench_snapshot_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&bench_trace_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&bench_startup_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&bench_calibration_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&bench_profile_request_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&bench_profile_status_message)) return false;
  /* Lifetime-long static backing; no message fini/reallocation is performed. */
  bench_snapshot_message.data.data = bench_snapshot_words;
  bench_snapshot_message.data.capacity = MOTOR_BENCH_ROS_SNAPSHOT_WORDS;
  bench_trace_message.data.data = bench_trace_words;
  bench_trace_message.data.capacity = MOTOR_BENCH_ROS_TRACE_MAX_WORDS;
  bench_startup_message.data.data = bench_trace_words;
  bench_startup_message.data.capacity = MOTOR_BENCH_ROS_TRACE_MAX_WORDS;
  bench_calibration_message.data.data = bench_calibration_words;
  bench_calibration_message.data.capacity = MOTOR_BENCH_ROS_CALIBRATION_WORDS;
  bench_profile_request_message.data.data = bench_profile_request_words;
  bench_profile_request_message.data.capacity = MOTOR_BENCH_PROFILE_REQUEST_WORDS;
  bench_profile_status_message.data.data = bench_profile_status_words;
  bench_profile_status_message.data.capacity = MOTOR_BENCH_PROFILE_STATUS_WORDS;
#endif
  if (!init_joint_feedback() ||
      !sensor_msgs__msg__JointState__init(&zero_state_message) ||
      !microros_stm32h723_bridge__msg__HardwareStatus__init(&status_message) ||
      !microros_stm32h723_bridge__msg__JointCommand__init(&command_message) ||
      !microros_stm32h723_bridge__msg__JointCommandMasked__init(&command_masked_message) ||
      !microros_stm32h723_bridge__msg__JointCommandV2__init(&command_v2_message) ||
      !microros_stm32h723_bridge__msg__MotorControlStatus__init(&motor_control_message) ||
      !microros_stm32h723_bridge__srv__MotorControl_Request__init(&motor_control_request) ||
      !microros_stm32h723_bridge__srv__MotorControl_Response__init(&motor_control_response) ||
#if !MOTOR_BENCH_JOINT7_POSVEL
      !microros_stm32h723_bridge__srv__ReadMotorParameters_Request__init(&parameter_request) ||
      !microros_stm32h723_bridge__srv__ReadMotorParameters_Response__init(&parameter_response) ||
#endif
      !std_msgs__msg__UInt32__init(&zero_get_message) ||
      !std_msgs__msg__UInt32__init(&zero_set_message) ||
      !std_msgs__msg__UInt32MultiArray__init(&zero_status_message) ||
      !std_msgs__msg__UInt32MultiArray__init(
          &microros_diagnostics_message)) {
    return false;
  }
  if (!rosidl_runtime_c__String__Sequence__init(
          &zero_state_message.name, MOTOR_BRIDGE_JOINT_COUNT) ||
      !rosidl_runtime_c__float64__Sequence__init(
          &zero_state_message.position, MOTOR_BRIDGE_JOINT_COUNT) ||
      !rosidl_runtime_c__uint32__Sequence__init(
          &zero_status_message.data, 6U) ||
      !rosidl_runtime_c__uint32__Sequence__init(
          &microros_diagnostics_message.data, 24U)) {
    return false;
  }
  for (uint32_t i = 0U; i < MOTOR_BRIDGE_JOINT_COUNT; i++) {
    if (!rosidl_runtime_c__String__assign(
            &zero_state_message.name.data[i], joint_names[i])) return false;
  }
  return rosidl_runtime_c__String__assign(
           &status_message.header.frame_id, "base_link") &&
         rosidl_runtime_c__String__assign(&motor_control_message.header.frame_id, "base_link") &&
         rosidl_runtime_c__String__assign(
           &zero_state_message.header.frame_id, "motor_zero_offset");
}

void StartMicrorosTask(void *argument)
{
  (void)argument;
  // micro-ROS 配置 - 使用 USB CDC 传输层
  rmw_uros_set_custom_transport(
    true,
    NULL,
    cubemx_transport_open,
    cubemx_transport_close,
    cubemx_transport_write,
    cubemx_transport_read);

  // 设置 FreeRTOS 内存分配器
  rcl_allocator_t freeRTOS_allocator = rcutils_get_zero_initialized_allocator();
  freeRTOS_allocator.allocate = microros_allocate;
  freeRTOS_allocator.deallocate = microros_deallocate;
  freeRTOS_allocator.reallocate = microros_reallocate;
  freeRTOS_allocator.zero_allocate = microros_zero_allocate;

  if (!rcutils_set_default_allocator(&freeRTOS_allocator)) {
    for(;;) { osDelay(1000); }
  }

  if (!init_ros_messages()) {
    motor_bridge_force_disable(MOTOR_FAULT_NONE);
    wake_for_stop();
    for (;;) { osDelay(1000U); }
  }

  rcl_allocator_t allocator = rcl_get_default_allocator();
  uint32_t reconnect_delay_ms = 250U;
  for (;;) {
    /* Only discard residue before discovery, never on an in-session ping. */
    microros_usb_discard_session_rx();
    if (rmw_uros_ping_agent(100, 3) != RMW_RET_OK) {
      osDelay(reconnect_delay_ms);
      if (reconnect_delay_ms < 2000U) reconnect_delay_ms *= 2U;
      continue;
    }

    rclc_support_t support = {0};
    rcl_node_t node = rcl_get_zero_initialized_node();
    rcl_subscription_t subscription = rcl_get_zero_initialized_subscription();
    rcl_subscription_t zero_get_subscription =
      rcl_get_zero_initialized_subscription();
    rcl_subscription_t zero_set_subscription =
      rcl_get_zero_initialized_subscription();
    rcl_subscription_t subscription_masked = rcl_get_zero_initialized_subscription();
    rcl_subscription_t subscription_v2 = rcl_get_zero_initialized_subscription();
    rcl_service_t motor_service = rcl_get_zero_initialized_service();
#if !MOTOR_BENCH_JOINT7_POSVEL
    rcl_service_t parameter_service = rcl_get_zero_initialized_service();
    bool parameter_service_ready = false;
#endif
    rcl_timer_t timer = rcl_get_zero_initialized_timer();
    rclc_executor_t executor = rclc_executor_get_zero_initialized_executor();
    joint_state_publisher = rcl_get_zero_initialized_publisher();
    status_publisher = rcl_get_zero_initialized_publisher();
    motor_control_publisher = rcl_get_zero_initialized_publisher();
    zero_state_publisher = rcl_get_zero_initialized_publisher();
    zero_status_publisher = rcl_get_zero_initialized_publisher();
    microros_diagnostics_publisher = rcl_get_zero_initialized_publisher();
#if MOTOR_BENCH_JOINT7_POSVEL
    bench_snapshot_publisher = rcl_get_zero_initialized_publisher();
    bench_trace_publisher = rcl_get_zero_initialized_publisher();
    bench_startup_publisher = rcl_get_zero_initialized_publisher();
    bool bench_startup_publisher_ready = false;
    bool bench_snapshot_publisher_ready = false;
    bool bench_trace_publisher_ready = false;
    bench_calibration_publisher = rcl_get_zero_initialized_publisher();
    bool bench_calibration_publisher_ready = false;
    bench_profile_publisher = rcl_get_zero_initialized_publisher();
    rcl_subscription_t bench_profile_subscription = rcl_get_zero_initialized_subscription();
    bool bench_profile_publisher_ready = false;
    bool bench_profile_subscription_ready = false;
#endif
    bool initialized = false;
    bool support_ready = false;
    bool node_ready = false;
    bool subscription_ready = false;
    bool subscription_v2_ready = false;
    bool subscription_masked_ready = false;
    bool motor_service_ready = false;
    bool motor_control_publisher_ready = false;
    bool zero_get_subscription_ready = false;
    bool zero_set_subscription_ready = false;
    bool joint_publisher_ready = false;
    bool status_publisher_ready = false;
    bool zero_state_publisher_ready = false;
    bool zero_status_publisher_ready = false;
    bool microros_diagnostics_publisher_ready = false;
    bool timer_ready = false;
    bool executor_ready = false;

    support_ready = rclc_support_init(&support, 0, NULL, &allocator) == RCL_RET_OK;
    if (support_ready) {
      node_ready = rclc_node_init_default(
        &node, "stm32h723_motor_bridge", "", &support) == RCL_RET_OK;
    }
    if (node_ready) {
      subscription_ready = rclc_subscription_init_best_effort(
          &subscription, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, JointCommand),
          "/stm32/joint_commands") == RCL_RET_OK;
      subscription_masked_ready = rclc_subscription_init_best_effort(
          &subscription_masked, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, JointCommandMasked),
          "/stm32/joint_commands_masked") == RCL_RET_OK;
      subscription_v2_ready = rclc_subscription_init_best_effort(
          &subscription_v2, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, JointCommandV2),
          "/stm32/joint_commands_v2") == RCL_RET_OK;
      motor_service_ready = rclc_service_init_default(
          &motor_service, &node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(microros_stm32h723_bridge, srv, MotorControl),
          "/stm32/motor_control") == RCL_RET_OK;
#if !MOTOR_BENCH_JOINT7_POSVEL
      parameter_service_ready = rclc_service_init_default(
          &parameter_service, &node,
          ROSIDL_GET_SRV_TYPE_SUPPORT(microros_stm32h723_bridge, srv, ReadMotorParameters),
          "/stm32/read_motor_parameters") == RCL_RET_OK;
#endif
      motor_control_publisher_ready = rclc_publisher_init_best_effort(
          &motor_control_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, MotorControlStatus),
          "/stm32/motor_control_status") == RCL_RET_OK;
      zero_get_subscription_ready = rclc_subscription_init_best_effort(
          &zero_get_subscription, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
          "/stm32/zero_position/get") == RCL_RET_OK;
      zero_set_subscription_ready = rclc_subscription_init_best_effort(
          &zero_set_subscription, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32),
          "/stm32/zero_position/set") == RCL_RET_OK;
      joint_publisher_ready = rclc_publisher_init_best_effort(
          &joint_state_publisher, &node,
#if MOTOR_COMPACT_FEEDBACK
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, CompactJointState),
          "/stm32/joint_states_compact") == RCL_RET_OK;
#else
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
          "/stm32/joint_states") == RCL_RET_OK;
#endif
      status_publisher_ready = rclc_publisher_init_best_effort(
          &status_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(microros_stm32h723_bridge, msg, HardwareStatus),
          "/stm32/status") == RCL_RET_OK;
      zero_state_publisher_ready = rclc_publisher_init_best_effort(
          &zero_state_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, JointState),
          "/stm32/zero_position/state") == RCL_RET_OK;
      zero_status_publisher_ready = rclc_publisher_init_best_effort(
          &zero_status_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/zero_position/status") == RCL_RET_OK;
      microros_diagnostics_publisher_ready = rclc_publisher_init_best_effort(
          &microros_diagnostics_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/microros_diagnostics") == RCL_RET_OK;
#if MOTOR_BENCH_JOINT7_POSVEL
      bench_snapshot_publisher_ready = rclc_publisher_init_best_effort(
          &bench_snapshot_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_snapshot") == RCL_RET_OK;
      bench_trace_publisher_ready = rclc_publisher_init_best_effort(
          &bench_trace_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_trace") == RCL_RET_OK;
      bench_startup_publisher_ready = rclc_publisher_init_best_effort(
          &bench_startup_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_startup_trace") == RCL_RET_OK;
      bench_calibration_publisher_ready = rclc_publisher_init_best_effort(
          &bench_calibration_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_calibration") == RCL_RET_OK;
      bench_profile_publisher_ready = rclc_publisher_init_best_effort(
          &bench_profile_publisher, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_profile/status") == RCL_RET_OK;
      bench_profile_subscription_ready = rclc_subscription_init_best_effort(
          &bench_profile_subscription, &node,
          ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, UInt32MultiArray),
          "/stm32/joint7_bench_profile/request") == RCL_RET_OK;
#endif
      timer_ready = rclc_timer_init_default(
        &timer, &support, RCL_MS_TO_NS(MICROROS_PERIOD_MS), publish_timer_callback) == RCL_RET_OK;
    }
    if (subscription_ready && subscription_v2_ready && subscription_masked_ready && motor_service_ready &&
        motor_control_publisher_ready && zero_get_subscription_ready &&
        zero_set_subscription_ready && joint_publisher_ready &&
        status_publisher_ready && zero_state_publisher_ready &&
        zero_status_publisher_ready && microros_diagnostics_publisher_ready &&
#if MOTOR_BENCH_JOINT7_POSVEL
        bench_snapshot_publisher_ready && bench_trace_publisher_ready &&
        bench_calibration_publisher_ready && bench_startup_publisher_ready &&
        bench_profile_publisher_ready && bench_profile_subscription_ready &&
#else
        parameter_service_ready &&
#endif
        timer_ready) {
      executor_ready = rclc_executor_init(
        &executor, &support.context, 8U, &allocator) == RCL_RET_OK;
    }
    if (executor_ready &&
        rclc_executor_add_subscription(&executor, &subscription_masked, &command_masked_message,
                                       joint_command_masked_callback, ON_NEW_DATA) == RCL_RET_OK &&
        rclc_executor_add_subscription(&executor, &subscription_v2, &command_v2_message,
                                       joint_command_v2_callback, ON_NEW_DATA) == RCL_RET_OK &&
        rclc_executor_add_service(&executor, &motor_service, &motor_control_request,
                                 &motor_control_response, motor_control_callback) == RCL_RET_OK &&
        rclc_executor_add_subscription(&executor, &subscription, &command_message,
                                       joint_command_callback, ON_NEW_DATA) == RCL_RET_OK &&
        rclc_executor_add_subscription(&executor, &zero_get_subscription,
                                       &zero_get_message, zero_get_callback,
                                       ON_NEW_DATA) == RCL_RET_OK &&
        rclc_executor_add_subscription(&executor, &zero_set_subscription,
                                       &zero_set_message, zero_set_callback,
                                       ON_NEW_DATA) == RCL_RET_OK &&
#if MOTOR_BENCH_JOINT7_POSVEL
        rclc_executor_add_subscription(&executor, &bench_profile_subscription,
                                       &bench_profile_request_message, bench_profile_callback,
                                       ON_NEW_DATA) == RCL_RET_OK &&
#else
        rclc_executor_add_service(&executor, &parameter_service, &parameter_request,
                                 &parameter_response, parameter_callback) == RCL_RET_OK &&
#endif
        rclc_executor_add_timer(&executor, &timer) == RCL_RET_OK) {
      initialized = true;
      reconnect_delay_ms = 250U;
      published_zero_sequence = UINT32_MAX;
      published_zero_signature = UINT32_MAX;
      last_zero_publish_ms = 0U;
      last_control_publish_ms = 0U;
      last_diagnostics_publish_ms = HAL_GetTick() - 3U * MICROROS_DIAGNOSTICS_PERIOD_MS / 4U;
#if MOTOR_BENCH_JOINT7_POSVEL
      last_bench_snapshot_ms = 0U;
      last_bench_poll_ms = 0U;
      last_bench_trace_ms = 0U;
      bench_trace_sequence = 0U;
      bench_startup_sequence = 0U;
      bench_publish_startup_next = true;
#endif
      microros_diagnostics.session_generation++;
      MT_LOG(MT_SESSION, 0U, microros_diagnostics.session_generation, 0U);
      microros_diagnostics.consecutive_ping_failures = 0U;
      microros_diagnostics.consecutive_spin_failures = 0U;
      microros_clock_reset(&microros_clock);
      microros_sync_clock();
    }

    /* Offset the first ping from initial synchronization and diagnostics. */
    uint32_t last_ping_ms = HAL_GetTick() - MICROROS_PING_PERIOD_MS / 2U;
    uint32_t immediate_spins = 0U;
    while (initialized) {
      int64_t timer_ns = 0;
      if (rcl_timer_get_time_until_next_call(&timer, &timer_ns) != RCL_RET_OK) {
        rcl_reset_error();
        timer_ns = RCL_MS_TO_NS(1U);
      }
      uint32_t budget = microros_wait_budget(timer_ns, HAL_GetTick() - last_ping_ms,
        microros_monotonic_ms(), microros_clock.next_attempt_ms);
      TickType_t spin_tick = xTaskGetTickCount();
      MT_START(spin_start);
      rcl_ret_t spin_result = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(budget));
      MT_END(MT_SPIN_WORK, spin_start);
      microros_diagnostics.last_spin_return_code = (uint32_t)spin_result;
      if (spin_result == RCL_RET_OK || spin_result == RCL_RET_TIMEOUT) {
        microros_diagnostics.consecutive_spin_failures = 0U;
      } else {
        microros_diagnostics.spin_failure_count++;
        microros_diagnostics.consecutive_spin_failures++;
        if (microros_diagnostics.consecutive_spin_failures >=
            MICROROS_FAILURE_LIMIT) {
          microros_diagnostics.last_exit_reason =
            MICROROS_EXIT_SPIN_ERROR;
          break;
        }
      }
      if (microros_clock_due(&microros_clock, microros_monotonic_ms())) {
        microros_sync_clock();
        /* Dispatch buffered input through the checked executor before ping. */
        continue;
      }
      if ((uint32_t)(HAL_GetTick() - last_ping_ms) >=
          MICROROS_PING_PERIOD_MS) {
        last_ping_ms = HAL_GetTick();
        MT_START(ping_start);
        rmw_ret_t ping_result =
          rmw_uros_ping_agent(MICROROS_PING_TIMEOUT_MS, 1U);
        MT_END(MT_PING_WORK, ping_start);
        MT_LOG(MT_PING, 0U, ping_result, 0U);
        microros_diagnostics.last_ping_return_code = (uint32_t)ping_result;
        if (ping_result == RMW_RET_OK) {
          microros_diagnostics.consecutive_ping_failures = 0U;
        } else {
          microros_diagnostics.ping_failure_count++;
          microros_diagnostics.consecutive_ping_failures++;
          if (microros_diagnostics.consecutive_ping_failures >=
              MICROROS_FAILURE_LIMIT) {
            microros_diagnostics.last_exit_reason =
              MICROROS_EXIT_PING_FAILURES;
            break;
          }
        }
        /* Drain any session input that arrived during the blocking ping. */
        continue;
      }
      /* A normal spin already blocked on RX or the nearest deadline. If
       * middleware returns early with no work, bound empty same-tick spins.
       * Never sleep through ready bytes. The timer may already be due. */
      if (xTaskGetTickCount() != spin_tick) {
        immediate_spins = 0U;
      } else if (++immediate_spins >= MICROROS_SPIN_BURST) {
        immediate_spins = 0U;
        if (budget != 0U) (void)microros_usb_wait_rx(1U);
      }
    }

    if (!initialized) {
      microros_diagnostics.last_exit_reason = MICROROS_EXIT_INIT_FAILURE;
    }

    microros_clock_reset(&microros_clock);
    rcl_ret_t fini_result = RCL_RET_OK;
    if (support_ready) {
      rmw_context_t *rmw_context = rcl_context_get_rmw_context(&support.context);
      if (rmw_context != NULL) {
        rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0U);
      }
    }
    if (executor_ready) fini_result = rclc_executor_fini(&executor);
    if (timer_ready) fini_result = rcl_timer_fini(&timer);
    if (subscription_masked_ready) fini_result = rcl_subscription_fini(&subscription_masked, &node);
    if (subscription_v2_ready) fini_result = rcl_subscription_fini(&subscription_v2, &node);
    if (motor_service_ready) fini_result = rcl_service_fini(&motor_service, &node);
#if !MOTOR_BENCH_JOINT7_POSVEL
    motor_bridge_cancel_parameters();
    if (parameter_service_ready) fini_result = rcl_service_fini(&parameter_service, &node);
#endif
    if (motor_control_publisher_ready) fini_result = rcl_publisher_fini(&motor_control_publisher, &node);
    if (subscription_ready) fini_result = rcl_subscription_fini(&subscription, &node);
    if (zero_set_subscription_ready) fini_result = rcl_subscription_fini(&zero_set_subscription, &node);
    if (zero_get_subscription_ready) fini_result = rcl_subscription_fini(&zero_get_subscription, &node);
#if MOTOR_BENCH_JOINT7_POSVEL
    if (bench_profile_subscription_ready) fini_result = rcl_subscription_fini(&bench_profile_subscription, &node);
    if (bench_profile_publisher_ready) fini_result = rcl_publisher_fini(&bench_profile_publisher, &node);
    if (bench_calibration_publisher_ready) fini_result = rcl_publisher_fini(&bench_calibration_publisher, &node);
    if (bench_startup_publisher_ready) fini_result = rcl_publisher_fini(&bench_startup_publisher, &node);
    if (bench_trace_publisher_ready) fini_result = rcl_publisher_fini(&bench_trace_publisher, &node);
    if (bench_snapshot_publisher_ready) fini_result = rcl_publisher_fini(&bench_snapshot_publisher, &node);
#endif
    if (microros_diagnostics_publisher_ready) fini_result = rcl_publisher_fini(&microros_diagnostics_publisher, &node);
    if (zero_status_publisher_ready) fini_result = rcl_publisher_fini(&zero_status_publisher, &node);
    if (zero_state_publisher_ready) fini_result = rcl_publisher_fini(&zero_state_publisher, &node);
    if (status_publisher_ready) fini_result = rcl_publisher_fini(&status_publisher, &node);
    if (joint_publisher_ready) fini_result = rcl_publisher_fini(&joint_state_publisher, &node);
    if (node_ready) fini_result = rcl_node_fini(&node);
    if (support_ready) fini_result = rclc_support_fini(&support);
    (void)fini_result;
    osDelay(reconnect_delay_ms);
    if (reconnect_delay_ms < 2000U) reconnect_delay_ms *= 2U;
  }
}

/* USER CODE END Application */

