#ifndef _CRC8_H_
#define _CRC8_H_

#include "common.h"

// CRC-8 parameters used by the MCU/OpenART protocol:
// polynomial=0x07, init=0x00, no reflection, no final xor.
uint8_t crc8(const uint8_t *data, uint16_t len);

#endif
