#ifndef DUMP1090_RX_IQ_H
#define DUMP1090_RX_IQ_H

#include <stdint.h>

/* UHD sc16 to the decoder's unsigned, centered IQ format. Scale is applied
 * after the ADC; it cannot recover a signal absent from the RF input. */
uint8_t uhdRxSc16ToU8(int16_t sample, unsigned int scale);

#endif
