#include "hil_bench_attitude.h"
#include "hil_crc32.h"

#include <float.h>
#include <string.h>

#define ATTITUDE_PAYLOAD_SIZE 17U
#define ATTITUDE_CRC_OFFSET   33U

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "HIL attitude requires IEEE 754 binary32");

static void write_u32_le(uint8_t *bytes, uint32_t value)
{
  for (size_t i = 0U; i < 4U; ++i)
  {
    bytes[i] = (uint8_t)(value >> (8U * i));
  }
}

void HilBenchAttitude_Encode(const HilBenchAttitude *attitude,
                            uint8_t wire[HIL_BENCH_ATTITUDE_WIRE_SIZE])
{
  uint8_t decoded[HIL_BENCH_ATTITUDE_WIRE_SIZE - 2U] = {1U, 0x7fU, ATTITUDE_PAYLOAD_SIZE, 0U};
  write_u32_le(&decoded[4], attitude->source_sample_seq);
  write_u32_le(&decoded[8], (uint32_t)attitude->source_sample_time_us);
  write_u32_le(&decoded[12], (uint32_t)(attitude->source_sample_time_us >> 32U));
  for (size_t i = 0U; i < 4U; ++i)
  {
    uint32_t bits;
    memcpy(&bits, &attitude->q_body_to_ned[i], sizeof(bits));
    write_u32_le(&decoded[16U + 4U * i], bits);
  }
  decoded[32] = attitude->fresh ? 1U : 0U;
  write_u32_le(&decoded[ATTITUDE_CRC_OFFSET], Hil_Crc32(decoded, ATTITUDE_CRC_OFFSET));

  /* A fixed 37-byte record is too short to fill a COBS code block. */
  size_t code_index = 0U;
  uint8_t code = 1U;
  for (size_t i = 0U; i < sizeof(decoded); ++i)
  {
    if (decoded[i] == 0U)
    {
      wire[code_index] = code;
      code_index = i + 1U;
      code = 1U;
    }
    else
    {
      wire[i + 1U] = decoded[i];
      ++code;
    }
  }
  wire[code_index] = code;
  wire[HIL_BENCH_ATTITUDE_WIRE_SIZE - 1U] = 0U;
}
