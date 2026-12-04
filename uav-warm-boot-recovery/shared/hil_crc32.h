#ifndef HIL_CRC32_H
#define HIL_CRC32_H

#include <stddef.h>
#include <stdint.h>

static inline uint32_t Hil_Crc32(const uint8_t *bytes, size_t length)
{
  uint32_t crc = UINT32_MAX;
  for (size_t index = 0U; index < length; ++index)
  {
    crc ^= bytes[index];
    for (unsigned int bit = 0U; bit < 8U; ++bit)
    {
      uint32_t mask = 0U - (crc & 1U);
      crc = (crc >> 1U) ^ (UINT32_C(0xEDB88320) & mask);
    }
  }
  return crc ^ UINT32_MAX;
}

#endif
