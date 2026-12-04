#include "hil_bench_attitude.h"
#include "hil_crc32.h"

#include "hil_wire.h"

#define ATTITUDE_PAYLOAD_SIZE 17U
#define ATTITUDE_CRC_OFFSET   33U

void HilBenchAttitude_Encode(const HilBenchAttitude *attitude,
                            uint8_t wire[HIL_BENCH_ATTITUDE_WIRE_SIZE])
{
  uint8_t decoded[HIL_BENCH_ATTITUDE_WIRE_SIZE - 2U] = {1U, 0x7fU, ATTITUDE_PAYLOAD_SIZE, 0U};
  HilWire_WriteU32(&decoded[4], attitude->source_sample_seq);
  HilWire_WriteU32(&decoded[8], (uint32_t)attitude->source_sample_time_us);
  HilWire_WriteU32(&decoded[12], (uint32_t)(attitude->source_sample_time_us >> 32U));
  for (size_t i = 0U; i < 4U; ++i)
  {
    HilWire_WriteFloat(&decoded[16U + 4U * i], attitude->q_body_to_ned[i]);
  }
  decoded[32] = attitude->fresh ? 1U : 0U;
  HilWire_WriteU32(&decoded[ATTITUDE_CRC_OFFSET], Hil_Crc32(decoded, ATTITUDE_CRC_OFFSET));

  HilWire_EncodeShortCobs(decoded, sizeof(decoded), wire);
}
