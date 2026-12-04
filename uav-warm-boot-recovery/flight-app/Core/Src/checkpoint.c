#include "checkpoint.h"
#include "hil_crc32.h"
#include <math.h>
#include <stdatomic.h>

#define COMMIT_MARKER UINT32_C(0x434B5054)
#define EPOCH_TAG UINT32_C(0x45500000)
_Static_assert(sizeof(RetainedState) <= 1024, "checkpoint reservation exceeded");
_Static_assert(sizeof(Checkpoint) == 64, "update layout version for format changes");

static void ordered(void)
{
#if defined(__arm__) || defined(__thumb__)
  __asm__ volatile ("dsb sy" ::: "memory");
#else
  atomic_thread_fence(memory_order_seq_cst);
#endif
}

static bool valid(const volatile CheckpointSlot *slot, Checkpoint *candidate)
{
  if (slot->marker != COMMIT_MARKER)
    return false;
  *candidate = slot->body;
  if (candidate->version != 1 ||
      slot->crc != Hil_Crc32((const uint8_t *)candidate, sizeof(*candidate)))
    return false;
  float norm2 = 0;
  for (unsigned i = 0; i < 4; ++i)
    norm2 += candidate->q[i] * candidate->q[i];
  if (!(norm2 >= 0.9801f && norm2 <= 1.0201f))
    return false;
  for (unsigned i = 0; i < 3; ++i)
    if (!(fabsf(candidate->bias[i]) <= 0.1f))
      return false;
  return true;
}

int Checkpoint_Newest(const volatile RetainedState *state, Checkpoint *saved)
{
  int newest = -1;
  for (int i = 0; i < 2; ++i)
  {
    Checkpoint candidate;
    if (valid(&state->slots[i], &candidate) &&
        (newest < 0 || (candidate.generation != saved->generation &&
         candidate.generation - saved->generation < UINT32_C(0x80000000))))
    {
      *saved = candidate;
      newest = i;
    }
  }
  return newest;
}

void Checkpoint_Clear(volatile RetainedState *state)
{
  state->slots[0].marker = 0;
  state->slots[1].marker = 0;
  ordered();
}

void Checkpoint_Write(volatile CheckpointSlot *slot, const Checkpoint *body, bool interrupt_write)
{
  slot->marker = 0;
  ordered();
  slot->body = *body;
  slot->crc = Hil_Crc32((const uint8_t *)body, sizeof(*body));
  ordered();
  if (!interrupt_write)
  {
    slot->marker = COMMIT_MARKER;
    ordered();
  }
}

uint8_t Checkpoint_NextEpoch(volatile RetainedState *state, bool power_reset)
{
  uint32_t word = state->epoch_word;
  uint8_t epoch = 0;
  if (!power_reset && (word & 0xffff0000U) == EPOCH_TAG &&
      ((word ^ (word >> 8)) & 0xffU) == 0xffU)
    epoch = (word + 1U) & 0x7fU;
  state->epoch_word = EPOCH_TAG | ((uint32_t)(uint8_t)~epoch << 8) | epoch;
  ordered();
  return epoch;
}

bool Checkpoint_Quiet(const float gyro[3], const float bias[3])
{
  float norm2 = 0;
  for (unsigned i = 0; i < 3; ++i)
  {
    float rate = gyro[i] - bias[i];
    norm2 += rate * rate;
  }
  return norm2 < 0.2f * 0.2f;
}

bool Checkpoint_CanResume(const Checkpoint *saved, const HilSensorSample *sample)
{
  uint32_t steps = sample->sample_seq - saved->sequence;
  if (steps == 0 || steps > 50 || sample->sample_time_us <= saved->time_us)
    return false;
  uint64_t age = sample->sample_time_us - saved->time_us;
  uint32_t expected_us = steps * 5000U;
  return age <= 250000U && age >= expected_us - 100U && age <= expected_us + 100U &&
         saved->quiet_samples >= RECOVERY_QUIET_SAMPLES &&
         Checkpoint_Quiet(sample->gyro_rad_s, saved->bias);
}
