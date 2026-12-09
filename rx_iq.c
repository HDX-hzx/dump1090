#include "rx_iq.h"

uint8_t uhdRxSc16ToU8(int16_t sample, unsigned int scale)
{
    int32_t value = (int32_t)sample * (int32_t)scale / 256 + 127;

    if (value < 0) return 0;
    if (value > 255) return 255;
    return (uint8_t)value;
}
