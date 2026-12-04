#ifndef CHECKPOINT_H
#define CHECKPOINT_H
#include "hil_sensor.h"

#include "../../../shared/boot_record.h"
enum { RECOVERY_COLD = 1, RECOVERY_FULL = 2, RECOVERY_QUIET_SAMPLES = 10 };
int Checkpoint_Newest(const volatile RetainedState *state, Checkpoint *saved);
void Checkpoint_Clear(volatile RetainedState *state);
void Checkpoint_Write(volatile CheckpointSlot *slot, const Checkpoint *body, bool interrupt_write);
uint8_t Checkpoint_NextEpoch(volatile RetainedState *state, bool power_reset);
bool Checkpoint_Quiet(const float gyro[3], const float bias[3]);
bool Checkpoint_CanResume(const Checkpoint *saved, const HilSensorSample *sample);
#endif
