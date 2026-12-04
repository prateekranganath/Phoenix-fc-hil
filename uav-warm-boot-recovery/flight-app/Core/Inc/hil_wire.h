#ifndef HIL_WIRE_H
#define HIL_WIRE_H

#include <float.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

_Static_assert(sizeof(float) == sizeof(uint32_t) && FLT_RADIX == 2 &&
               FLT_MANT_DIG == 24 && FLT_MAX_EXP == 128,
               "HIL requires IEEE 754 binary32");

static inline void HilWire_WriteU32(uint8_t *bytes, uint32_t value)
{
  for (size_t i = 0U; i < 4U; ++i)
  {
    bytes[i] = (uint8_t)(value >> (8U * i));
  }
}

static inline void HilWire_WriteFloat(uint8_t *bytes, float value)
{
  uint32_t bits;
  memcpy(&bits, &value, sizeof(bits));
  HilWire_WriteU32(bytes, bits);
}

/* Only for decoded records shorter than 254 bytes. Wire needs length + 2 bytes. */
static inline void HilWire_EncodeShortCobs(const uint8_t *decoded, size_t length,
                                           uint8_t *wire)
{
  size_t code_index = 0U;
  uint8_t code = 1U;
  for (size_t i = 0U; i < length; ++i)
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
  wire[length + 1U] = 0U;
}

#endif
