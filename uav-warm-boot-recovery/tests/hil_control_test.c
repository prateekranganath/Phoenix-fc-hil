#include "hil_control.h"

#include <assert.h>
#include <math.h>
#include <string.h>

static void check_mixer(void)
{
  static const float identity[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  static const float zero[3] = {0.0f, 0.0f, 0.0f};
  static const float torque_signs[3][4] = {
    {-1.0f, 1.0f, 1.0f, -1.0f},
    {1.0f, -1.0f, 1.0f, -1.0f},
    {1.0f, 1.0f, -1.0f, -1.0f},
  };
  const float hover = 9.80665f / 24.0f;
  HilController controller = {0};
  float motors[4];
  HilController_Update(&controller, identity, zero, 0.005f, motors);
  for (unsigned int motor = 0; motor < 4; ++motor)
  {
    assert(fabsf(motors[motor] - hover) < 1.0e-6f);
  }
  for (unsigned int axis = 0; axis < 3; ++axis)
  {
    controller = (HilController){0};
    float rate[3] = {0};
    rate[axis] = 0.15f;
    HilController_Update(&controller, identity, rate, 0.005f, motors);
    assert(fabsf(controller.rate_integral[axis] + 0.00075f) < 1.0e-7f);
    for (unsigned int motor = 0; motor < 4; ++motor)
    {
      assert((motors[motor] - hover) * torque_signs[axis][motor] < 0.0f);
    }
  }

  const float fast_yaw[3] = {0.0f, 0.0f, 100.0f};
  for (unsigned int step = 0; step < 8; ++step)
  {
    HilController_Update(&controller, identity, fast_yaw, 0.005f, motors);
  }
  assert(controller.rate_integral[2] == -2.0f);
  assert(motors[0] == 0.0f && motors[1] == 0.0f);
  assert(motors[2] == 1.0f && motors[3] == 1.0f);
}

static void check_phoenix_frame(void)
{
  const HilActuator actuator = {
    .source_sample_seq = 0x01020304U,
    .flags = 1,
    .motors = {0.125f, 0.25f, 0.5f, 1.0f},
    .q_body_to_ned = {0.5f, -0.5f, 0.5f, -0.5f},
  };
  /* Produced by Phoenix hil_bridge.encode(ActuatorFrame(..., BootPath.NONE, True)). */
  static const uint8_t expected[] = {
    0x04, 0x01, 0x02, 0x26, 0x05, 0x04, 0x03, 0x02, 0x01, 0x01, 0x01, 0x02,
    0x3e, 0x01, 0x03, 0x80, 0x3e, 0x01, 0x01, 0x02, 0x3f, 0x01, 0x03, 0x80,
    0x3f, 0x01, 0x01, 0x02, 0x3f, 0x01, 0x01, 0x02, 0xbf, 0x01, 0x01, 0x02,
    0x3f, 0x01, 0x01, 0x02, 0xbf, 0x06, 0x01, 0xb7, 0xb2, 0x79, 0x33, 0x00,
  };
  uint8_t wire[HIL_ACTUATOR_WIRE_SIZE];
  HilActuator_Encode(&actuator, wire);
  assert(sizeof(expected) == sizeof(wire));
  assert(memcmp(wire, expected, sizeof(wire)) == 0);
}

int main(void)
{
  check_mixer();
  check_phoenix_frame();
  return 0;
}
