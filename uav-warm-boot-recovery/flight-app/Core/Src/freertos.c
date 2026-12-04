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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "usart.h"
#include "hil_link.h"
#if !HIL_LINK_LOOPBACK
#include "attitude_estimator.h"
#if HIL_LINK_CONTROL
#include "checkpoint.h"
#endif
#include <math.h>
#include <stdio.h>
#include <string.h>

/* Request floating-point formatting from newlib-nano for this console. */
__asm__(".global _printf_float");
#endif

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#if !HIL_LINK_LOOPBACK
typedef enum
{
  ATTITUDE_WAITING_FOR_SAMPLE,
  ATTITUDE_TRACKING_RELATIVE,
  ATTITUDE_STALE,
  ATTITUDE_LINK_LOST,
} AttitudeTaskStatus;

typedef struct
{
  AttitudeTaskStatus status;
  uint32_t samples_used;
  uint32_t samples_skipped;
  uint32_t samples_rejected;
  uint32_t segments_started;
  uint32_t source_sample_seq;
  uint64_t source_sample_time_us;
  float q_body_to_ned[4];
  uint32_t last_update_cycles;
  uint32_t max_update_cycles;
  uint32_t stack_low_water_bytes;
} AttitudeTaskDebug;
#endif

typedef enum
{
  RTOS_FAULT_ASSERT = 1,
  RTOS_FAULT_STACK_OVERFLOW,
  RTOS_FAULT_ALLOCATION,
} RtosFaultReason;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#if !HIL_LINK_LOOPBACK
#define ATTITUDE_MAX_SENSOR_GAP_US 25000U
#define ATTITUDE_STALE_MS          25U
#define CONSOLE_PERIOD_MS          1000U
#endif

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */
static const osThreadAttr_t hil_link_attributes = {
  .name = "hilLink",
  .stack_size = 768U,
  .priority = osPriorityAboveNormal,
};

#if !HIL_LINK_LOOPBACK
static const osThreadAttr_t attitude_task_attributes = {
  .name = "attitude",
  .stack_size = 1536U,
  .priority = osPriorityNormal,
};

/* Written by the estimator task and inspected over SWD during HIL tests. */
static volatile AttitudeTaskDebug attitude_debug;
#if HIL_LINK_CONTROL
static volatile RetainedState retained __attribute__((section(".noinit.checkpoint")));
static uint8_t boot_epoch, boot_path;
static int restore_slot = -1;
static uint32_t restore_sequence;
static const char *seed_reason = "waiting";
#endif
static HilSensorSample console_sample;
static const osThreadAttr_t console_attributes = {
  .name = "console", .stack_size = 3072U, .priority = osPriorityBelowNormal,
};
#endif

/* The debugger can inspect this record after a fatal RTOS fault. */
static volatile struct
{
  RtosFaultReason reason;
  const char *file;
  uint32_t line;
  TaskHandle_t task;
} rtos_fault;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
#if !HIL_LINK_LOOPBACK
static void AttitudeTask(void *argument);
static void ConsoleTask(void *argument);
#endif

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  Console_InitLock();
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  if (defaultTaskHandle == NULL)
  {
    Error_Handler();
  }
  if (osThreadNew(HilLink_Task, NULL, &hil_link_attributes) == NULL)
  {
    Error_Handler();
  }
#if !HIL_LINK_LOOPBACK
  if (osThreadNew(AttitudeTask, NULL, &attitude_task_attributes) == NULL ||
      osThreadNew(ConsoleTask, NULL, &console_attributes) == NULL)
  {
    Error_Handler();
  }
#endif
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
    osDelay(500U);
  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
static void report_rtos_fault(RtosFaultReason reason, const char *file,
                              uint32_t line, TaskHandle_t task)
{
  __disable_irq();
  rtos_fault.file = file;
  rtos_fault.line = line;
  rtos_fault.task = task;
  rtos_fault.reason = reason;
  Error_Handler();
}

void App_RtosAssert(const char *file, uint32_t line)
{
  report_rtos_fault(RTOS_FAULT_ASSERT, file, line, NULL);
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
  (void)name;
  report_rtos_fault(RTOS_FAULT_STACK_OVERFLOW, NULL, 0U, task);
}

void vApplicationMallocFailedHook(void)
{
  report_rtos_fault(RTOS_FAULT_ALLOCATION, NULL, 0U, NULL);
}

#if !HIL_LINK_LOOPBACK
#if HIL_LINK_BENCH_TELEMETRY
static void publish_bench_attitude(bool fresh)
{
  HilBenchAttitude attitude = {
    .source_sample_time_us = attitude_debug.source_sample_time_us,
    .source_sample_seq = attitude_debug.source_sample_seq,
    .fresh = fresh,
  };
  for (size_t i = 0U; i < 4U; ++i)
  {
    attitude.q_body_to_ned[i] = attitude_debug.q_body_to_ned[i];
  }
  HilLink_PublishBenchAttitude(&attitude);
}
#endif


static void print_console_line(const char *line, int length, size_t capacity)
{
  if (length <= 0 || (size_t)length >= capacity)
  {
    return;
  }
  Console_Lock();
  (void)HAL_UART_Transmit(&huart2, (const uint8_t *)line, (uint16_t)length, 100U);
  Console_Unlock();
}

static void print_console_warnings(HilRxCounts rx, uint32_t skipped, uint32_t rejected)
{
  char line[160];

  if (rx.bad_size || rx.bad_cobs || rx.bad_header || rx.bad_crc)
  {
    int length = snprintf(line, sizeof(line),
        "USART1 RX drops | frame size=%lu COBS=%lu sensor header=%lu CRC=%lu\r\n",
        (unsigned long)rx.bad_size, (unsigned long)rx.bad_cobs,
        (unsigned long)rx.bad_header, (unsigned long)rx.bad_crc);
    print_console_line(line, length, sizeof(line));
  }
  if (skipped || rejected)
  {
    int length = snprintf(line, sizeof(line),
        "Estimator input | skipped=%lu rejected=%lu\r\n",
        (unsigned long)skipped, (unsigned long)rejected);
    print_console_line(line, length, sizeof(line));
  }
}

/* All formatting and serial I/O run below the link and estimator priorities. */
static void ConsoleTask(void *argument)
{
  (void)argument;
  static const char *const states[] = {"waiting", "tracking", "stale", "link lost"};
  char line[256];
  int length = snprintf(line, sizeof(line),
      "USART1 expects HIL v1 at %lu 8N1, no flow control | USART2 console %lu\r\n",
      (unsigned long)huart1.Init.BaudRate, (unsigned long)huart2.Init.BaudRate);
  print_console_line(line, length, sizeof(line));

  HilRxCounts previous_rx = {0};
  uint32_t previous_tick = osKernelGetTickCount();
  uint32_t previous_skipped = 0U;
  uint32_t previous_rejected = 0U;
  AttitudeTaskStatus previous_status = ATTITUDE_WAITING_FOR_SAMPLE;
  bool quiet_reported = false;

  for (;;)
  {
    osDelay(pdMS_TO_TICKS(CONSOLE_PERIOD_MS));
    taskENTER_CRITICAL();
    HilSensorSample sample = console_sample;
    AttitudeTaskDebug attitude = attitude_debug;
    HilRxCounts rx = HilLink_GetRxCounts();
    taskEXIT_CRITICAL();
    uint32_t now = osKernelGetTickCount();
    uint32_t elapsed = now - previous_tick;
    HilRxCounts interval = {
      .bytes = rx.bytes - previous_rx.bytes,
      .parsed = rx.parsed - previous_rx.parsed,
      .bad_size = rx.bad_size - previous_rx.bad_size,
      .bad_cobs = rx.bad_cobs - previous_rx.bad_cobs,
      .bad_header = rx.bad_header - previous_rx.bad_header,
      .bad_crc = rx.bad_crc - previous_rx.bad_crc,
    };
    bool quiet = interval.bytes == 0U;

    if (!quiet || !quiet_reported || attitude.status != previous_status)
    {
#if HIL_LINK_CONTROL
      length = snprintf(line, sizeof(line),
          "recovery csr=%08lx epoch=%u path=%u reason=%s slot=%d saved_seq=%lu segments=%lu skipped=%lu (+%lu)\r\n",
          (unsigned long)hil_reset_flags, boot_epoch, boot_path, seed_reason, restore_slot,
          (unsigned long)restore_sequence, (unsigned long)attitude.segments_started,
          (unsigned long)attitude.samples_skipped,
          (unsigned long)(attitude.samples_skipped - previous_skipped));
      print_console_line(line, length, sizeof(line));
#endif
      const char *state = states[attitude.status];
      if (interval.parsed != 0U)
      {
        bool dropped = interval.bad_size || interval.bad_cobs || interval.bad_header || interval.bad_crc;
        uint64_t rate = ((uint64_t)interval.parsed * configTICK_RATE_HZ + elapsed / 2U) / elapsed;
        length = snprintf(line, sizeof(line),
            "USART1 %s %lu valid/s | valid=%lu used=%lu | %s",
            dropped ? "DEGRADED" : "OK", (unsigned long)rate,
            (unsigned long)rx.parsed, (unsigned long)attitude.samples_used, state);
      }
      else if (quiet)
      {
        length = snprintf(line, sizeof(line), "USART1 %s | estimate %s",
            rx.parsed == 0U ? "waiting for HIL data" : "no new frames", state);
      }
      else
      {
        length = snprintf(line, sizeof(line),
            "USART1 receiving bytes without a valid HIL frame | estimate %s", state);
      }

      if (length >= 0 && (size_t)length < sizeof(line) && attitude.segments_started != 0U)
      {
        const float *q = attitude.q_body_to_ned;
        const float to_deg = 57.2957795f;
        float roll = atan2f(2*(q[0]*q[1]+q[2]*q[3]), 1-2*(q[1]*q[1]+q[2]*q[2]));
        float sin_pitch = 2*(q[0]*q[2]-q[3]*q[1]);
        float pitch = asinf(fmaxf(-1, fminf(1, sin_pitch)));
        float yaw = atan2f(2*(q[0]*q[3]+q[1]*q[2]), 1-2*(q[2]*q[2]+q[3]*q[3]));
        const float *g = sample.gyro_rad_s, *a = sample.accel_m_s2, *m = sample.mag_uT;
        /* Split the uint64 timestamp for newlib-nano. */
        int extra = snprintf(line + length, sizeof(line) - (size_t)length,
            " | seq=%lu t=%lu.%03lus | rel R/P/Y(deg)=%+.1f/%+.1f/%+.1f"
            " | gyro(rad/s)=[%.2g %.2g %.2g] accel(m/s2)=[%.2g %.2g %.2g]"
            " mag(uT)=[%.2g %.2g %.2g]",
            (unsigned long)sample.sample_seq, (unsigned long)(sample.sample_time_us / 1000000U),
            (unsigned long)(sample.sample_time_us / 1000U % 1000U),
            roll*to_deg, pitch*to_deg, yaw*to_deg, g[0],g[1],g[2], a[0],a[1],a[2], m[0],m[1],m[2]);
        if (extra < 0 || (size_t)extra >= sizeof(line) - (size_t)length)
        {
          length = -1;
        }
        else
        {
          length += extra;
        }
      }
      if (length >= 0 && (size_t)length + 2U < sizeof(line))
      {
        line[length++] = '\r';
        line[length++] = '\n';
        print_console_line(line, length, sizeof(line));
      }
    }

    print_console_warnings(interval, attitude.samples_skipped - previous_skipped,
                           attitude.samples_rejected - previous_rejected);
    previous_rx = rx;
    previous_skipped = attitude.samples_skipped;
    previous_rejected = attitude.samples_rejected;
    previous_status = attitude.status;
    previous_tick = now;
    quiet_reported = quiet;
  }
}

static void AttitudeTask(void *argument)
{
  (void)argument;

  static const float initial_q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
#if HIL_LINK_CONTROL
  /* Phoenix starts level and north. This fixed bias belongs to its sensor model. */
  static const float gyro_bias_rad_s[3] = {0.020f, -0.015f, 0.010f};
  HilController controller = {0};
  bool control_seeded = false;
  bool power_reset = (hil_reset_flags & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0;
  boot_epoch = Checkpoint_NextEpoch(&retained, power_reset);
  boot_path = RECOVERY_COLD;
  Checkpoint saved = {0};
  if (!power_reset && BOOT_DECISION->magic == BOOT_RECORD_MAGIC &&
      ((BOOT_DECISION->flags ^ hil_reset_flags) & 0xFE000000U) == 0)
  {
    int slot = BOOT_DECISION->slot;
    if ((slot == 0 || slot == 1) && Checkpoint_Valid(&retained.slots[slot], &saved))
      restore_slot = slot;
  }
  BOOT_DECISION->magic = 0;
  bool restore_pending = restore_slot >= 0;
  if (!restore_pending)
    Checkpoint_Clear(&retained);
  restore_sequence = saved.sequence;
  unsigned next_slot = restore_pending ? (unsigned)(restore_slot ^ 1) : 0;
  uint32_t generation = saved.generation;
  unsigned quiet_samples = 0;
#else
  static const float gyro_bias_rad_s[3] = {0.0f, 0.0f, 0.0f};
#endif

  AttitudeEstimator estimator = {0};
  bool have_observed_sample = false;
  bool have_usable_sample = false;
  uint32_t observed_seq = 0U;
  uint64_t observed_time_us = 0U;
  uint32_t last_usable_tick = 0U;
  osThreadId_t self = osThreadGetId();

  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;

  for (;; osDelay(1U))
  {
    HilSensorSample sample;
    bool available = HilLink_GetLatestSensor(&sample);
    uint32_t now = osKernelGetTickCount();
    if (!available && have_observed_sample)
    {
      attitude_debug.status = ATTITUDE_LINK_LOST;
    }
    else if (attitude_debug.status == ATTITUDE_TRACKING_RELATIVE &&
             now - last_usable_tick >= pdMS_TO_TICKS(ATTITUDE_STALE_MS))
    {
      attitude_debug.status = ATTITUDE_STALE;
#if HIL_LINK_BENCH_TELEMETRY
      publish_bench_attitude(false);
#endif
    }

    /* A sample can remain in the latest-sample slot across polls, including
     * after the stream has stopped.
     */
    if (!available || (have_observed_sample &&
                       sample.sample_seq == observed_seq &&
                       sample.sample_time_us == observed_time_us))
    {
      continue;
    }
    have_observed_sample = true;
    observed_seq = sample.sample_seq;
    observed_time_us = sample.sample_time_us;

    /* Unsigned subtraction handles wrap from UINT32_MAX to zero. */
    uint32_t seq_delta = sample.sample_seq - attitude_debug.source_sample_seq;
#if HIL_LINK_CONTROL
    /* A fresh Phoenix launch starts at zero. Only re-seed inside its known start window. */
    if (have_usable_sample && sample.sample_seq < 5 && sample.sample_time_us <= 25000 &&
        attitude_debug.source_sample_time_us > sample.sample_time_us &&
        attitude_debug.source_sample_time_us - sample.sample_time_us > ATTITUDE_MAX_SENSOR_GAP_US &&
        sample.sample_seq < attitude_debug.source_sample_seq)
    {
      Checkpoint_Clear(&retained);
      have_usable_sample = false;
      attitude_debug.status = ATTITUDE_WAITING_FOR_SAMPLE;
      boot_path = RECOVERY_COLD;
      seed_reason = "stream_restart";
    }
#endif
    if (have_usable_sample && (seq_delta == 0U || seq_delta >= 0x80000000U ||
                              sample.sample_time_us <= attitude_debug.source_sample_time_us))
    {
      ++attitude_debug.samples_rejected;
      continue;
    }

    AttitudeEstimatorResult result = ATTITUDE_ESTIMATOR_NEEDS_INIT;
    uint32_t elapsed_cycles = 0U;
    /* A receive delay marks the output stale. Sensor time decides whether
     * propagation can resume from the retained attitude. */
    if (attitude_debug.status == ATTITUDE_TRACKING_RELATIVE ||
        attitude_debug.status == ATTITUDE_STALE)
    {
      uint32_t start_cycles = DWT->CYCCNT;
      result = AttitudeEstimator_Update(&estimator, sample.sample_time_us, sample.gyro_rad_s);
      elapsed_cycles = DWT->CYCCNT - start_cycles;
    }

    if (result == ATTITUDE_ESTIMATOR_DISCONTINUITY || result == ATTITUDE_ESTIMATOR_NEEDS_INIT)
    {
      const float *seed = initial_q;
      const float *bias = gyro_bias_rad_s;
#if HIL_LINK_CONTROL
      bool fresh_start = !have_usable_sample && sample.sample_seq < 5 &&
                         sample.sample_time_us <= 25000;
      bool warm = !fresh_start && restore_pending && Checkpoint_CanResume(&saved, &sample);
      restore_pending = false;
      control_seeded = warm || fresh_start;
      controller = (HilController){0};
      quiet_samples = 0;
      if (warm)
      {
        seed = saved.q;
        bias = saved.bias;
        boot_path = RECOVERY_FULL;
        seed_reason = "warm_full";
      }
      else
      {
        Checkpoint_Clear(&retained);
        boot_path = RECOVERY_COLD;
        if (!fresh_start)
          seed_reason = "no_trusted_reference";
        else if (attitude_debug.segments_started == 0)
          seed_reason = "phoenix_start";
      }
#endif
      if (!AttitudeEstimator_Init(&estimator, seed, bias,
                                  ATTITUDE_MAX_SENSOR_GAP_US))
      {
        Error_Handler();
      }
      result = AttitudeEstimator_Update(&estimator, sample.sample_time_us, sample.gyro_rad_s);
      if (result != ATTITUDE_ESTIMATOR_PRIMED && attitude_debug.status == ATTITUDE_TRACKING_RELATIVE)
      {
        attitude_debug.status = ATTITUDE_STALE;
#if HIL_LINK_BENCH_TELEMETRY
        publish_bench_attitude(false);
#endif
      }
    }

    if (result == ATTITUDE_ESTIMATOR_PRIMED)
    {
      ++attitude_debug.segments_started;
    }
    else if (result == ATTITUDE_ESTIMATOR_UPDATED)
    {
      attitude_debug.last_update_cycles = elapsed_cycles;
      if (elapsed_cycles > attitude_debug.max_update_cycles)
      {
        attitude_debug.max_update_cycles = elapsed_cycles;
      }
    }
    else
    {
      ++attitude_debug.samples_rejected;
      continue;
    }

    if (have_usable_sample)
    {
      attitude_debug.samples_skipped += seq_delta - 1U;
    }
#if HIL_LINK_CONTROL
    HilActuator actuator = {.source_sample_seq = sample.sample_seq, .boot_path = boot_path,
                            .flags = (uint8_t)(boot_epoch << 1)};
    memcpy(actuator.q_body_to_ned, estimator.q_body_to_ned, sizeof(actuator.q_body_to_ned));
    if (control_seeded && (result == ATTITUDE_ESTIMATOR_UPDATED || boot_path == RECOVERY_FULL))
    {
      float rate_rad_s[3];
      for (size_t i = 0U; i < 3U; ++i)
      {
        rate_rad_s[i] = sample.gyro_rad_s[i] - estimator.gyro_bias_rad_s[i];
      }
      float dt_s = result == ATTITUDE_ESTIMATOR_PRIMED ? 0.0f : (float)(sample.sample_time_us - attitude_debug.source_sample_time_us) *
                   1.0e-6f;
      actuator.flags |= 1U;
      HilController_Update(&controller, actuator.q_body_to_ned, rate_rad_s, dt_s,
                           actuator.motors);
      if (seq_delta != 1 || result == ATTITUDE_ESTIMATOR_PRIMED)
        quiet_samples = 0;
      if (!Checkpoint_Quiet(sample.gyro_rad_s, estimator.gyro_bias_rad_s))
        quiet_samples = 0;
      else if (quiet_samples < RECOVERY_QUIET_SAMPLES)
        ++quiet_samples;

      Checkpoint record = {.version = 1, .generation = ++generation, .sequence = sample.sample_seq,
                           .time_us = sample.sample_time_us, .quiet_samples = quiet_samples};
      memcpy(record.q, estimator.q_body_to_ned, sizeof(record.q));
      memcpy(record.bias, estimator.gyro_bias_rad_s, sizeof(record.bias));
      memcpy(record.integral, controller.rate_integral, sizeof(record.integral));
      bool tear = false;
#if HIL_FAULT_INJECTION
      HilSensorResult fault = HilLink_TakeFault();
      tear = fault == HIL_TEST_TORN;
#endif
      Checkpoint_Write(&retained.slots[next_slot], &record, tear);
      next_slot ^= 1U;
#if HIL_FAULT_INJECTION
      if (fault == HIL_TEST_COLD)
        Checkpoint_Clear(&retained);
      if (fault != HIL_SENSOR_INCOMPLETE)
        NVIC_SystemReset();
#endif
    }
    HilLink_PublishActuator(&actuator);
#endif
    console_sample = sample;
    for (size_t i = 0U; i < 4U; ++i)
    {
      attitude_debug.q_body_to_ned[i] = estimator.q_body_to_ned[i];
    }
    attitude_debug.source_sample_seq = sample.sample_seq;
    attitude_debug.source_sample_time_us = sample.sample_time_us;
    attitude_debug.stack_low_water_bytes = osThreadGetStackSpace(self);
    ++attitude_debug.samples_used;
    last_usable_tick = now;
    have_usable_sample = true;
    attitude_debug.status = ATTITUDE_TRACKING_RELATIVE;
#if HIL_LINK_BENCH_TELEMETRY
    publish_bench_attitude(true);
#endif
  }
}
#endif

/* USER CODE END Application */

