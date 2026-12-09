#ifndef DUMP1090_TX_IQ_H
#define DUMP1090_TX_IQ_H

#include <stddef.h>
#include <stdint.h>

/* IQ components are interleaved as I0,Q0,I1,Q1,... . sample_count counts
 * complex IQ samples, while samples contains sample_count * 2 int16_t values. */
struct txIqBuffer {
    int16_t *samples;
    size_t sample_count;
};

enum txIqStatus {
    TX_IQ_OK = 0,
    TX_IQ_INVALID_ARGUMENT,
    TX_IQ_OPEN_ERROR,
    TX_IQ_SEEK_ERROR,
    TX_IQ_EMPTY_FILE,
    TX_IQ_ODD_BYTE_COUNT,
    TX_IQ_TOO_LARGE,
    TX_IQ_READ_ERROR,
    TX_IQ_ALLOCATION_ERROR
};

void txIqBufferInit(struct txIqBuffer *buffer);
void txIqBufferFree(struct txIqBuffer *buffer);

enum txIqStatus txIqConvertIq8s(const int8_t *input, size_t byte_count,
    struct txIqBuffer *output, char *error, size_t error_size);

enum txIqStatus txIqLoadIq8sFile(const char *path,
    struct txIqBuffer *output, char *error, size_t error_size);

enum txIqStatus txIqToDump1090U8(const struct txIqBuffer *input,
    uint8_t **output, size_t *byte_count, char *error, size_t error_size);

const char *txIqStatusName(enum txIqStatus status);

#endif
