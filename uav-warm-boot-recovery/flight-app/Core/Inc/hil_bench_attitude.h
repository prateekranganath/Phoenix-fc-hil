#ifndef HIL_BENCH_ATTITUDE_H
#define HIL_BENCH_ATTITUDE_H

#include <stdbool.h>
#include <stdint.h>

#define HIL_BENCH_ATTITUDE_WIRE_SIZE 39U

typedef struct
{
  uint64_t source_sample_time_us;
  uint32_t source_sample_seq;
  float q_body_to_ned[4];
  bool fresh;
} HilBenchAttitude;

/* Bench-only message type 0x7f, COBS framed with a trailing zero. */
void HilBenchAttitude_Encode(const HilBenchAttitude *attitude,
                            uint8_t wire[HIL_BENCH_ATTITUDE_WIRE_SIZE]);

#endif
