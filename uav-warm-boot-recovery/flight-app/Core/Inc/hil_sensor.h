#ifndef HIL_SENSOR_H
#define HIL_SENSOR_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifndef HIL_FAULT_INJECTION
#define HIL_FAULT_INJECTION 0
#endif

#define HIL_SENSOR_ENCODED_SIZE 57U

typedef struct
{
  uint64_t sample_time_us;
  uint32_t sample_seq;
  float gyro_rad_s[3];
  float accel_m_s2[3];
  float mag_uT[3];
} HilSensorSample;

typedef struct
{
  uint8_t encoded[HIL_SENSOR_ENCODED_SIZE];
  size_t length;
  bool discard_until_delimiter;
} HilSensorParser;

typedef enum
{
  HIL_SENSOR_INCOMPLETE,
  HIL_SENSOR_VALID,
  HIL_SENSOR_BAD_SIZE,
  HIL_SENSOR_BAD_COBS,
  HIL_SENSOR_BAD_HEADER,
  HIL_SENSOR_BAD_CRC,
#if HIL_FAULT_INJECTION
  HIL_TEST_TORN, HIL_TEST_COLD, HIL_TEST_RESET,
#endif
} HilSensorResult;

/* Reports the rejection reason at a delimiter. Empty delimiters are ignored. */
HilSensorResult HilSensor_PushByteWithStatus(HilSensorParser *parser, uint8_t byte,
                                           HilSensorSample *sample);

/* Zero-initialize the parser. Feed bytes in order across any transport boundary.
 * Returns true and writes sample only when a complete valid frame ends.
 */
bool HilSensor_PushByte(HilSensorParser *parser, uint8_t byte, HilSensorSample *sample);

#endif
