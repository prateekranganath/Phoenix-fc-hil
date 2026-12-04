#include "hil_link.h"

#include "FreeRTOS.h"
#include "cmsis_os2.h"
#include "task.h"
#include "usart.h"

#include <string.h>

#define RX_BUFFER_SIZE 512U
#define RX_PROGRESS    (1U << 0)
#define UART_ERROR     (1U << 2)
#define MAX_RESTARTS   3U
#define RESTART_DELAY  pdMS_TO_TICKS(10U)
#define RESTART_WINDOW pdMS_TO_TICKS(1000U)

#if HIL_LINK_LOOPBACK || HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
#define TX_COMPLETE    (1U << 1)
#endif
#if HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
#define TX_PENDING     (1U << 3)
#endif

static uint8_t rx_buffer[RX_BUFFER_SIZE];
/* Keep a stable copy while TX DMA runs or the parser handles the bytes. */
static uint8_t rx_staging[RX_BUFFER_SIZE];

/* The callback counters have one writer (the USART1/DMA IRQs at equal priority).
 * The link task owns the other counters. Inspect them over SWD.
 */
static volatile struct
{
  uint32_t uart_error_events;
  uint32_t last_uart_error;
  uint32_t parity_errors;
  uint32_t noise_errors;
  uint32_t framing_errors;
  uint32_t uart_overruns;
  uint32_t dma_errors;
  uint32_t ring_overruns;
  uint32_t rx_start_failures;
  uint32_t tx_start_failures;
  uint32_t restart_attempts;
  uint32_t unread_samples_replaced;
  uint32_t stack_low_water_bytes;
} hil_link_debug;

#if !HIL_LINK_LOOPBACK
static HilRxCounts rx_counts;
#if HIL_FAULT_INJECTION && HIL_LINK_CONTROL
static HilSensorResult pending_fault;
static uint32_t fault_tick;
static volatile uint32_t fault_commands;
HilSensorResult HilLink_TakeFault(void)
{
  taskENTER_CRITICAL();
  HilSensorResult fault = osKernelGetTickCount() - fault_tick <= pdMS_TO_TICKS(25) ?
                          pending_fault : HIL_SENSOR_INCOMPLETE;
  pending_fault = HIL_SENSOR_INCOMPLETE;
  taskEXIT_CRITICAL();
  return fault;
}
#endif

HilRxCounts HilLink_GetRxCounts(void)
{
  taskENTER_CRITICAL();
  HilRxCounts counts = rx_counts;
  taskEXIT_CRITICAL();
  return counts;
}

static HilSensorSample latest_sensor;
static bool latest_sensor_valid;
static bool latest_sensor_read;

bool HilLink_GetLatestSensor(HilSensorSample *sample)
{
  taskENTER_CRITICAL();
  bool valid = latest_sensor_valid;
  if (valid)
  {
    *sample = latest_sensor;
    latest_sensor_read = true;
  }
  taskEXIT_CRITICAL();
  return valid;
}
#endif

static osThreadId_t volatile link_task;
static volatile bool link_active;
static volatile uint32_t rx_produced;
static volatile uint32_t pending_uart_errors;

#if HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
#if HIL_LINK_CONTROL
#define TX_FRAME_SIZE HIL_ACTUATOR_WIRE_SIZE
#else
#define TX_FRAME_SIZE HIL_BENCH_ATTITUDE_WIRE_SIZE
#endif
static uint8_t pending_frame[TX_FRAME_SIZE];
static bool frame_pending;
/* Byte zero resynchronizes Phoenix after an interrupted TX. */
static uint8_t frame_tx_buffer[1U + TX_FRAME_SIZE];

static void publish_frame(const uint8_t wire[TX_FRAME_SIZE])
{
  taskENTER_CRITICAL();
  if (link_active)
  {
    memcpy(pending_frame, wire, sizeof(pending_frame));
    frame_pending = true;
    /* Keep the task handle valid until the notification has been posted. */
    (void)osThreadFlagsSet(link_task, TX_PENDING);
  }
  taskEXIT_CRITICAL();
}

static bool take_pending_frame(void)
{
  taskENTER_CRITICAL();
  bool pending = frame_pending;
  if (pending)
  {
    memcpy(&frame_tx_buffer[1], pending_frame, sizeof(pending_frame));
    frame_pending = false;
  }
  taskEXIT_CRITICAL();
  return pending;
}

#if HIL_LINK_CONTROL
void HilLink_PublishActuator(const HilActuator *actuator)
{
  uint8_t wire[TX_FRAME_SIZE];
  HilActuator_Encode(actuator, wire);
  publish_frame(wire);
}
#else
void HilLink_PublishBenchAttitude(const HilBenchAttitude *attitude)
{
  uint8_t wire[TX_FRAME_SIZE];
  HilBenchAttitude_Encode(attitude, wire);
  publish_frame(wire);
}
#endif
#endif

/* The UART and DMA interrupts share a preemption priority.
 * Task-side sampling holds a critical section to serialize with them.
 */
static uint32_t sample_rx_progress(void)
{
  uint32_t produced = rx_produced;
  uint32_t position = RX_BUFFER_SIZE - __HAL_DMA_GET_COUNTER(huart1.hdmarx);
  uint32_t previous = produced % RX_BUFFER_SIZE;

  /* Read the live DMA cursor so a delayed HT/TC event cannot move it backward.
   * At least one sample per ring lap is required. Keep both HT and TC enabled.
   */
  produced += (position + RX_BUFFER_SIZE - previous) % RX_BUFFER_SIZE;
  rx_produced = produced;
  return produced;
}

static uint32_t rx_progress_from_task(void)
{
  taskENTER_CRITICAL();
  uint32_t produced = sample_rx_progress();
  taskEXIT_CRITICAL();
  return produced;
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
  (void)size;

  if (uart == &huart1 && link_active)
  {
    sample_rx_progress();
    osThreadFlagsSet(link_task, RX_PROGRESS);
  }
}

#if HIL_LINK_LOOPBACK || HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart1 && link_active)
  {
    osThreadFlagsSet(link_task, TX_COMPLETE);
  }
}
#endif

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
  if (uart == &huart1 && link_active)
  {
    uint32_t error = uart->ErrorCode;
    ++hil_link_debug.uart_error_events;
    hil_link_debug.last_uart_error = error;
    pending_uart_errors |= error;
    hil_link_debug.parity_errors += (error & HAL_UART_ERROR_PE) != 0U;
    hil_link_debug.noise_errors += (error & HAL_UART_ERROR_NE) != 0U;
    hil_link_debug.framing_errors += (error & HAL_UART_ERROR_FE) != 0U;
    hil_link_debug.uart_overruns += (error & HAL_UART_ERROR_ORE) != 0U;
    hil_link_debug.dma_errors += (error & HAL_UART_ERROR_DMA) != 0U;
    osThreadFlagsSet(link_task, UART_ERROR);
  }
}

static const char *run_link(void)
{
  uint32_t consumed = 0U;
  uint32_t wait_flags = RX_PROGRESS | UART_ERROR;
#if HIL_LINK_LOOPBACK || HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
  wait_flags |= TX_COMPLETE;
  bool tx_busy = false;
#endif
#if HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
  wait_flags |= TX_PENDING;
  bool sync_tx = HIL_LINK_CONTROL || hil_link_debug.restart_attempts != 0U;
#endif
#if !HIL_LINK_LOOPBACK
  HilSensorParser parser = {0};
#endif

  /* No callbacks from an old transfer may change the new cursor or TX state. */
  if ((osThreadFlagsClear(wait_flags) & osFlagsError) != 0U)
  {
    return "task notification clear failed";
  }
  taskENTER_CRITICAL();
  rx_produced = 0U;
  pending_uart_errors = 0U;
  link_active = true;
  HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(&huart1, rx_buffer, sizeof(rx_buffer));
  taskEXIT_CRITICAL();
  if (status != HAL_OK)
  {
    ++hil_link_debug.rx_start_failures;
    return "RX DMA start failed";
  }

  uint32_t last_stack_check = osKernelGetTickCount();
  for (;;)
  {
    uint32_t flags = osThreadFlagsWait(wait_flags, osFlagsWaitAny, osWaitForever);
    if ((flags & osFlagsError) != 0U)
    {
      return "task notification failed";
    }
    if ((flags & UART_ERROR) != 0U)
    {
      return "UART or DMA error";
    }
    uint32_t now = osKernelGetTickCount();
    if (now - last_stack_check >= pdMS_TO_TICKS(100U))
    {
      hil_link_debug.stack_low_water_bytes = osThreadGetStackSpace(link_task);
      last_stack_check = now;
    }
#if HIL_LINK_LOOPBACK || HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
    if ((flags & TX_COMPLETE) != 0U)
    {
      tx_busy = false;
    }
#endif
#if HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
    if (!tx_busy && take_pending_frame())
    {
      uint16_t offset = sync_tx ? 0U : 1U;
      if (HAL_UART_Transmit_DMA(&huart1, &frame_tx_buffer[offset],
                               (uint16_t)(sizeof(frame_tx_buffer) - offset)) != HAL_OK)
      {
        ++hil_link_debug.tx_start_failures;
        return "HIL frame TX DMA start failed";
      }
      sync_tx = false;
      tx_busy = true;
    }
#endif

    uint32_t available = rx_progress_from_task() - consumed;
    if (available > RX_BUFFER_SIZE)
    {
      ++hil_link_debug.ring_overruns;
      return "RX buffer overrun";
    }
#if HIL_LINK_LOOPBACK
    if (tx_busy)
    {
      continue;
    }
#endif
    if (available == 0U)
    {
      continue;
    }

    const volatile uint8_t *dma_data = rx_buffer;
    for (uint32_t index = 0U; index < available; ++index)
    {
      rx_staging[index] = dma_data[(consumed + index) % RX_BUFFER_SIZE];
    }
    if (rx_progress_from_task() - consumed > RX_BUFFER_SIZE)
    {
      ++hil_link_debug.ring_overruns;
      return "RX buffer overrun during copy";
    }

#if HIL_LINK_LOOPBACK
    if (HAL_UART_Transmit_DMA(&huart1, rx_staging, (uint16_t)available) != HAL_OK)
    {
      ++hil_link_debug.tx_start_failures;
      return "TX DMA start failed";
    }
    tx_busy = true;
#else
    rx_counts.bytes += available;
    HilSensorSample sample;
    for (uint32_t index = 0U; index < available; ++index)
    {
      HilSensorResult decoded = HilSensor_PushByteWithStatus(&parser, rx_staging[index], &sample);
      switch (decoded)
      {
#if HIL_FAULT_INJECTION
      case HIL_TEST_TORN:
      case HIL_TEST_COLD:
      case HIL_TEST_RESET:
#if HIL_LINK_CONTROL
        pending_fault = decoded;
        fault_tick = osKernelGetTickCount();
        ++fault_commands;
#endif
        break;
#endif
      case HIL_SENSOR_VALID:
        taskENTER_CRITICAL();
        if (latest_sensor_valid && !latest_sensor_read)
        {
          ++hil_link_debug.unread_samples_replaced;
        }
        ++rx_counts.parsed;
        latest_sensor = sample;
        latest_sensor_valid = true;
        latest_sensor_read = false;
        taskEXIT_CRITICAL();
        break;
      case HIL_SENSOR_BAD_SIZE:
        ++rx_counts.bad_size;
        break;
      case HIL_SENSOR_BAD_COBS:
        ++rx_counts.bad_cobs;
        break;
      case HIL_SENSOR_BAD_HEADER:
        ++rx_counts.bad_header;
        break;
      case HIL_SENSOR_BAD_CRC:
        ++rx_counts.bad_crc;
        break;
      case HIL_SENSOR_INCOMPLETE:
        break;
      }
    }
#endif
    consumed += available;
  }
}

static HAL_StatusTypeDef stop_link(void)
{
  taskENTER_CRITICAL();
  link_active = false;
#if !HIL_LINK_LOOPBACK
  latest_sensor_valid = false;
#endif
#if HIL_LINK_BENCH_TELEMETRY || HIL_LINK_CONTROL
  frame_pending = false;
#endif
  taskEXIT_CRITICAL();

  /* Reset both DMA directions. A DMA fault can end both HAL transfers. */
  return HAL_UART_Abort(&huart1);
}

static void write_console(const char *text)
{
  (void)HAL_UART_Transmit(&huart2, (const uint8_t *)text, (uint16_t)strlen(text), 100U);
}

static void report_error(const char *error, uint32_t uart_errors, const char *action)
{
#if HIL_LINK_LOOPBACK
  const char *prefix = "USART1 loopback: ";
#else
  const char *prefix = "USART1 HIL: ";
#endif
  static const struct
  {
    uint32_t flag;
    const char *description;
  } uart_faults[] = {
    {HAL_UART_ERROR_FE, " | framing error (check baud, 8N1 and wiring)"},
    {HAL_UART_ERROR_NE, " | line noise"},
    {HAL_UART_ERROR_PE, " | parity error"},
    {HAL_UART_ERROR_ORE, " | UART RX overrun"},
    {HAL_UART_ERROR_DMA, " | DMA fault"},
  };

  Console_Lock();
  write_console(prefix);
  write_console(error);
  for (size_t i = 0U; i < sizeof(uart_faults) / sizeof(uart_faults[0]); ++i)
  {
    if ((uart_errors & uart_faults[i].flag) != 0U)
    {
      write_console(uart_faults[i].description);
    }
  }
  write_console(action);
  Console_Unlock();
}

void HilLink_Task(void *argument)
{
  (void)argument;

  link_task = osThreadGetId();
  uint32_t previous_fault = osKernelGetTickCount();
  uint32_t restarts = 0U;
  for (;;)
  {
    const char *error = run_link();
    uint32_t now = osKernelGetTickCount();
    if (now - previous_fault >= RESTART_WINDOW)
    {
      restarts = 0U;
    }
    previous_fault = now;

    bool stopped = stop_link() == HAL_OK;
    bool retry = stopped && restarts < MAX_RESTARTS;
    hil_link_debug.stack_low_water_bytes = osThreadGetStackSpace(link_task);
    const char *action = " (restarting)\r\n";
    if (!retry)
    {
      action = stopped ? " (stopped: restart limit)\r\n" : " (stopped: UART abort failed)\r\n";
    }
    report_error(error, pending_uart_errors, action);
    if (!retry)
    {
      break;
    }
    ++restarts;
    ++hil_link_debug.restart_attempts;
    osDelay(RESTART_DELAY);
  }
  link_task = NULL;
  osThreadExit();
}
