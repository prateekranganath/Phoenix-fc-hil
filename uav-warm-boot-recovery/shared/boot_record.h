#ifndef BOOT_RECORD_H
#define BOOT_RECORD_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include "hil_crc32.h"
typedef struct
{
  uint64_t time_us;
  uint32_t sequence, generation, version, quiet_samples;
  float q[4], bias[3], integral[3];
} Checkpoint;

typedef struct
{
  uint32_t marker;
  Checkpoint body;
  uint32_t crc;
} CheckpointSlot;

typedef struct
{
  CheckpointSlot slots[2];
  uint32_t epoch_word;
} RetainedState;


#define COMMIT_MARKER UINT32_C(0x434B5054)
#define BOOT_RECORD_MAGIC UINT32_C(0x424F5401)
typedef struct { uint32_t magic, flags; int32_t slot; } BootDecision;
#define BOOT_DECISION ((volatile BootDecision *)0x200003F0U)
_Static_assert(sizeof(RetainedState) <= 0x3F0 && sizeof(BootDecision) <= 16, "retained overlap");
static inline bool Checkpoint_Valid(const volatile CheckpointSlot *slot, Checkpoint *candidate)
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

static inline int Checkpoint_Select(const volatile RetainedState *state, Checkpoint *saved)
{
  int newest = -1;
  for (int i = 0; i < 2; ++i)
  {
    Checkpoint candidate;
    if (Checkpoint_Valid(&state->slots[i], &candidate) &&
        (newest < 0 || (candidate.generation != saved->generation &&
         candidate.generation - saved->generation < UINT32_C(0x80000000))))
    {
      *saved = candidate;
      newest = i;
    }
  }
  return newest;
}

#endif
