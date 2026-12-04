#include "checkpoint.h"
#include "attitude_estimator.h"
#include "hil_control.h"
#include "hil_crc32.h"
#include "hil_wire.h"
#include <assert.h>
#include <math.h>
#include <string.h>

static void check_slots(void)
{
  RetainedState state = {0};
  Checkpoint selected = {0};
  Checkpoint record = {.version = 1, .generation = UINT32_MAX, .q = {1}};
  assert(Checkpoint_Newest(&state, &selected) == -1);
  Checkpoint_Write(&state.slots[1], &record, false);
  record.generation = 0;
  Checkpoint_Write(&state.slots[0], &record, true);
  assert(Checkpoint_Newest(&state, &selected) == 1);
  Checkpoint_Write(&state.slots[0], &record, false);
  assert(Checkpoint_Newest(&state, &selected) == 0);
  state.slots[0].body.time_us ^= 1;
  assert(Checkpoint_Newest(&state, &selected) == 1);
  record.bias[0] = NAN;
  Checkpoint_Write(&state.slots[0], &record, false);
  assert(Checkpoint_Newest(&state, &selected) == 1);
  record.bias[0] = 0.101f;
  Checkpoint_Write(&state.slots[0], &record, false);
  assert(Checkpoint_Newest(&state, &selected) == 1);
  record.bias[0] = 0;
  record.q[0] = 0.5f;
  Checkpoint_Write(&state.slots[0], &record, false);
  assert(Checkpoint_Newest(&state, &selected) == 1);
  Checkpoint_Clear(&state);
  assert(Checkpoint_Newest(&state, &selected) == -1);
  assert(Checkpoint_NextEpoch(&state, true) == 0);
  for (unsigned i = 1; i <= 128; ++i)
    assert(Checkpoint_NextEpoch(&state, false) == (i & 127));
}

static void check_resume(void)
{
  Checkpoint saved = {.version = 1, .generation = 17, .sequence = UINT32_MAX - 10,
                      .time_us = 1000000, .quiet_samples = 10, .q = {0.8f,0,0,0.6f},
                      .bias = {0.020f,-0.015f,0.010f}};
  HilSensorSample fresh = {.sample_seq = saved.sequence + 50, .sample_time_us = 1250000};
  assert(Checkpoint_CanResume(&saved, &fresh));
  fresh.sample_time_us++;
  assert(!Checkpoint_CanResume(&saved, &fresh));
  fresh.sample_time_us = saved.time_us + 5000;
  assert(!Checkpoint_CanResume(&saved, &fresh));
  fresh.sample_seq = saved.sequence + 1;
  --saved.quiet_samples;
  assert(!Checkpoint_CanResume(&saved, &fresh));
  ++saved.quiet_samples;
  fresh.gyro_rad_s[1] = 0.5f;
  assert(!Checkpoint_CanResume(&saved, &fresh));
  fresh.gyro_rad_s[1] = NAN;
  assert(!Checkpoint_CanResume(&saved, &fresh));
  memcpy(fresh.gyro_rad_s, saved.bias, sizeof(saved.bias));
  assert(Checkpoint_CanResume(&saved, &fresh));
  AttitudeEstimator estimator = {0};
  assert(AttitudeEstimator_Init(&estimator, saved.q, saved.bias, 25000));
  assert(AttitudeEstimator_Update(&estimator, fresh.sample_time_us, fresh.gyro_rad_s)
         == ATTITUDE_ESTIMATOR_PRIMED);
  assert(fabsf(estimator.q_body_to_ned[3] - 0.6f) < 1e-6f);
  fresh.sample_time_us = 5000;
  assert(!Checkpoint_CanResume(&saved, &fresh));
}

static HilSensorResult parse_command(uint8_t fault, uint16_t delay, bool corrupt)
{
  uint8_t body[11] = {1,3,3,0,fault,(uint8_t)delay,(uint8_t)(delay >> 8)};
  HilWire_WriteU32(body + 7, Hil_Crc32(body, 7) ^ (uint32_t)corrupt);
  uint8_t wire[13];
  HilWire_EncodeShortCobs(body, sizeof(body), wire);
  HilSensorSample sample = {0};
  HilSensorParser parser = {0};
  HilSensorResult result = HIL_SENSOR_INCOMPLETE;
  for (unsigned i = 0; i < sizeof(wire); ++i)
    result = HilSensor_PushByteWithStatus(&parser, wire[i], &sample);
  return result;
}

int main(void)
{
  check_slots();
  check_resume();
#if HIL_FAULT_INJECTION
  assert(parse_command(3,0,false) == HIL_TEST_TORN);
  assert(parse_command(4,0,false) == HIL_TEST_COLD);
  assert(parse_command(5,0,false) == HIL_TEST_RESET);
  assert(parse_command(5,0,true) == HIL_SENSOR_BAD_CRC);
  assert(parse_command(5,1,false) == HIL_SENSOR_BAD_HEADER);
  assert(parse_command(1,0,false) == HIL_SENSOR_BAD_HEADER);
#else
  assert(parse_command(5,0,false) == HIL_SENSOR_BAD_SIZE);
#endif
  return 0;
}
