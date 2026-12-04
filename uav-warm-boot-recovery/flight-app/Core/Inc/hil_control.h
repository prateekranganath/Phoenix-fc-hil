#ifndef HIL_CONTROL_H
#define HIL_CONTROL_H

#include <stdint.h>

#define HIL_ACTUATOR_WIRE_SIZE 48U

typedef struct
{
  float rate_integral[3];
} HilController;

typedef struct
{
  uint32_t source_sample_seq;
  float motors[4]; /* Normalized thrust, FR, RL, FL, RR. */
  float q_body_to_ned[4];
  uint8_t boot_path, flags;
} HilActuator;

/* Zero-initialize controller. Use a unit quaternion and finite body rates.
 * dt_s is the elapsed sensor time since the previous update.
 */
void HilController_Update(HilController *controller, const float q[4],
                          const float rate_rad_s[3], float dt_s, float motors[4]);

/* Phoenix HIL v1 type 2, flags bit 0 is control active, bits 1..7 are the boot epoch. */
void HilActuator_Encode(const HilActuator *actuator,
                        uint8_t wire[HIL_ACTUATOR_WIRE_SIZE]);

#endif
