#ifndef HIL_LINK_H
#define HIL_LINK_H

#include "hil_sensor.h"

/* Define HIL_LINK_LOOPBACK=1 for the USART1 DMA echo bench build. */
#ifndef HIL_LINK_LOOPBACK
#define HIL_LINK_LOOPBACK 0
#endif

#ifndef HIL_LINK_BENCH_TELEMETRY
#define HIL_LINK_BENCH_TELEMETRY 0
#endif

/* Define HIL_LINK_CONTROL=1 for the Phoenix simulator's actuator output. */
#ifndef HIL_LINK_CONTROL
#define HIL_LINK_CONTROL 0
#endif

#if (HIL_LINK_LOOPBACK + HIL_LINK_BENCH_TELEMETRY + HIL_LINK_CONTROL) > 1
#error "Select only one HIL USART1 transmit mode"
#endif

#if HIL_LINK_CONTROL
extern uint32_t hil_reset_flags;
#if HIL_FAULT_INJECTION
HilSensorResult HilLink_TakeFault(void);
#endif
#endif

void HilLink_Task(void *argument);

#if !HIL_LINK_LOOPBACK
typedef struct
{
  uint32_t bytes;
  uint32_t parsed;
  uint32_t bad_size;
  uint32_t bad_cobs;
  uint32_t bad_header;
  uint32_t bad_crc;
} HilRxCounts;

HilRxCounts HilLink_GetRxCounts(void);

/* Copies the latest complete sample. Call from task context.
 * Returns false before the first sample or after a transport failure.
 * The caller is responsible for checking freshness.
 */
bool HilLink_GetLatestSensor(HilSensorSample *sample);
#endif

#if HIL_LINK_BENCH_TELEMETRY
#include "hil_bench_attitude.h"

/* Latest-only queue for bench telemetry. Call from task context. */
void HilLink_PublishBenchAttitude(const HilBenchAttitude *attitude);
#endif

#if HIL_LINK_CONTROL
#include "hil_control.h"

/* Latest-only queue for Phoenix actuator frames. Call from task context. */
void HilLink_PublishActuator(const HilActuator *actuator);
#endif

#endif
