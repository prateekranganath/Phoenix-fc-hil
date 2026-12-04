#include "hil_sensor.h"
#include "hil_crc32.h"

#include <float.h>
#include <string.h>

#define SENSOR_DECODED_SIZE 56U
#define SENSOR_CRC_OFFSET   52U
#define SENSOR_PAYLOAD_SIZE 36U
#define SENSOR_VERSION      1U
#define SENSOR_MESSAGE_TYPE 1U

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "HIL sensor readings require IEEE 754 binary32");

static uint32_t read_u32_le(const uint8_t *bytes)
{
  return (uint32_t)bytes[0] | ((uint32_t)bytes[1] << 8U) |
         ((uint32_t)bytes[2] << 16U) | ((uint32_t)bytes[3] << 24U);
}

static float read_float_le(const uint8_t *bytes)
{
  uint32_t bits = read_u32_le(bytes);
  float value;
  memcpy(&value, &bits, sizeof(value));
  return value;
}

static bool decode_cobs(const uint8_t *encoded, size_t length, uint8_t *decoded, size_t decoded_size)
{
  size_t input = 0U;
  size_t output = 0U;
  while (input < length)
  {
    /* Delimiters never enter encoded[]. A frame this short cannot use 0xFF. */
    size_t count = (size_t)encoded[input++] - 1U;
    if (count > length - input ||
        count > decoded_size - output)
    {
      return false;
    }

    memcpy(&decoded[output], &encoded[input], count);
    input += count;
    output += count;

    if (input < length)
    {
      if (output == decoded_size)
      {
        return false;
      }
      decoded[output++] = 0U;
    }
  }
  return output == decoded_size;
}

static HilSensorResult decode_frame(const uint8_t *encoded, HilSensorSample *sample)
{
  uint8_t decoded[SENSOR_DECODED_SIZE];
  if (!decode_cobs(encoded, HIL_SENSOR_ENCODED_SIZE, decoded, sizeof(decoded)))
  {
    return HIL_SENSOR_BAD_COBS;
  }
  if (Hil_Crc32(decoded, SENSOR_CRC_OFFSET) != read_u32_le(&decoded[SENSOR_CRC_OFFSET]))
  {
    return HIL_SENSOR_BAD_CRC;
  }
  if (decoded[0] != SENSOR_VERSION || decoded[1] != SENSOR_MESSAGE_TYPE ||
      decoded[2] != SENSOR_PAYLOAD_SIZE || decoded[3] != 0U)
  {
    return HIL_SENSOR_BAD_HEADER;
  }

  sample->sample_seq = read_u32_le(&decoded[4]);
  sample->sample_time_us = read_u32_le(&decoded[8]) |
                           ((uint64_t)read_u32_le(&decoded[12]) << 32U);
  for (size_t axis = 0U; axis < 3U; ++axis)
  {
    sample->gyro_rad_s[axis] = read_float_le(&decoded[16U + 4U * axis]);
    sample->accel_m_s2[axis] = read_float_le(&decoded[28U + 4U * axis]);
    sample->mag_uT[axis] = read_float_le(&decoded[40U + 4U * axis]);
  }
  return HIL_SENSOR_VALID;
}

HilSensorResult HilSensor_PushByteWithStatus(HilSensorParser *parser, uint8_t byte,
                                           HilSensorSample *sample)
{
  if (byte == 0U)
  {
#if HIL_FAULT_INJECTION
    if (parser->length == 12U && !parser->discard_until_delimiter)
    {
      uint8_t command[11];
      parser->length = 0;
      if (!decode_cobs(parser->encoded, 12, command, sizeof(command)))
        return HIL_SENSOR_BAD_COBS;
      if (read_u32_le(command + 7) != Hil_Crc32(command, 7))
        return HIL_SENSOR_BAD_CRC;
      /* Only immediate test commands are supported in the software-reset trials. */
      if (command[0] == 1 && command[1] == 3 && command[2] == 3 && command[3] == 0 &&
          command[5] == 0 && command[6] == 0)
      {
        switch (command[4])
        {
        case 3: return HIL_TEST_TORN;
        case 4: return HIL_TEST_COLD;
        case 5: return HIL_TEST_RESET;
        }
      }
      return HIL_SENSOR_BAD_HEADER;
    }
#endif
    bool empty = parser->length == 0U;
    bool complete = parser->length == HIL_SENSOR_ENCODED_SIZE &&
                    !parser->discard_until_delimiter;
    parser->length = 0U;
    parser->discard_until_delimiter = false;
    if (empty)
    {
      return HIL_SENSOR_INCOMPLETE;
    }
    return complete ? decode_frame(parser->encoded, sample) : HIL_SENSOR_BAD_SIZE;
  }

  if (parser->length < HIL_SENSOR_ENCODED_SIZE)
  {
    parser->encoded[parser->length++] = byte;
  }
  else
  {
    parser->discard_until_delimiter = true;
  }
  return HIL_SENSOR_INCOMPLETE;
}

bool HilSensor_PushByte(HilSensorParser *parser, uint8_t byte, HilSensorSample *sample)
{
  return HilSensor_PushByteWithStatus(parser, byte, sample) == HIL_SENSOR_VALID;
}
