#include "hil_control.h"
#include "hil_crc32.h"
#include "hil_wire.h"

#include <math.h>

#define ACTUATOR_PAYLOAD_SIZE 38U
#define ACTUATOR_CRC_OFFSET   (4U + ACTUATOR_PAYLOAD_SIZE)

static float clamp(float value, float lower, float upper)
{
  return fminf(fmaxf(value, lower), upper);
}

void HilController_Update(HilController *controller, const float q[4],
                          const float rate_rad_s[3], float dt_s, float motors[4])
{
  /* Phoenix mock controller, with level/north target and fixed collective. */
  static const float angle_kp[3] = {6.0f, 6.0f, 2.0f};
  static const float rate_kp[3] = {15.0f, 15.0f, 8.0f};
  static const float rate_ki[3] = {20.0f, 20.0f, 4.0f};
  static const float inertia[3] = {0.010f, 0.010f, 0.018f};
  float shortest_rotation = q[0] < 0.0f ? 2.0f : -2.0f;
  float torque[3];
  for (size_t axis = 0U; axis < 3U; ++axis)
  {
    float rate_error = angle_kp[axis] * shortest_rotation * q[axis + 1U] -
                       rate_rad_s[axis];
    controller->rate_integral[axis] =
        clamp(controller->rate_integral[axis] + rate_error * dt_s, -2.0f, 2.0f);
    torque[axis] = inertia[axis] * (rate_kp[axis] * rate_error +
                                   rate_ki[axis] * controller->rate_integral[axis]);
  }

  /* Invert the Phoenix plant torque equations in FRD. */
  const float hover_thrust = 9.80665f / 4.0f; /* 1 kg airframe */
  float roll = torque[0] / (4.0f * 0.12f);
  float pitch = torque[1] / (4.0f * 0.12f);
  float yaw = torque[2] / (4.0f * 0.016f);
  motors[0] = clamp((hover_thrust - roll + pitch + yaw) / 6.0f, 0.0f, 1.0f);
  motors[1] = clamp((hover_thrust + roll - pitch + yaw) / 6.0f, 0.0f, 1.0f);
  motors[2] = clamp((hover_thrust + roll + pitch - yaw) / 6.0f, 0.0f, 1.0f);
  motors[3] = clamp((hover_thrust - roll - pitch - yaw) / 6.0f, 0.0f, 1.0f);
}

void HilActuator_Encode(const HilActuator *actuator,
                        uint8_t wire[HIL_ACTUATOR_WIRE_SIZE])
{
  uint8_t decoded[HIL_ACTUATOR_WIRE_SIZE - 2U] = {1U, 2U, ACTUATOR_PAYLOAD_SIZE, 0U};
  HilWire_WriteU32(&decoded[4], actuator->source_sample_seq);
  for (size_t i = 0U; i < 4U; ++i)
  {
    HilWire_WriteFloat(&decoded[8U + 4U * i], actuator->motors[i]);
    HilWire_WriteFloat(&decoded[24U + 4U * i], actuator->q_body_to_ned[i]);
  }
  decoded[40] = 0U; /* Phoenix BootPath.NONE in the no-reset baseline. */
  decoded[41] = 1U; /* ctrl_active, bit 0 */
  HilWire_WriteU32(&decoded[ACTUATOR_CRC_OFFSET], Hil_Crc32(decoded, ACTUATOR_CRC_OFFSET));
  HilWire_EncodeShortCobs(decoded, sizeof(decoded), wire);
}
