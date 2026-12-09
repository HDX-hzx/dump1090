#include "tx_iq.h"

#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define TX_IQ_SC16_SCALE 256

static void txIqSetError(char *error, size_t error_size, const char *message)
{
    if (error != NULL && error_size > 0)
        snprintf(error, error_size, "%s", message);
}

static void txIqSetFileError(char *error, size_t error_size,
    const char *operation, const char *path)
{
    if (error != NULL && error_size > 0) {
        snprintf(error, error_size, "%s '%s': %s", operation, path,
            strerror(errno));
    }
}

void txIqBufferInit(struct txIqBuffer *buffer)
{
    if (buffer == NULL) return;
    buffer->samples = NULL;
    buffer->sample_count = 0;
}

void txIqBufferFree(struct txIqBuffer *buffer)
{
    if (buffer == NULL) return;
    free(buffer->samples);
    txIqBufferInit(buffer);
}

enum txIqStatus txIqConvertIq8s(const int8_t *input, size_t byte_count,
    struct txIqBuffer *output, char *error, size_t error_size)
{
    int16_t *converted;
    size_t j;

    if (output == NULL || input == NULL || output->samples != NULL ||
        output->sample_count != 0) {
        txIqSetError(error, error_size, "invalid IQ conversion argument");
        return TX_IQ_INVALID_ARGUMENT;
    }
    if (byte_count == 0) {
        txIqSetError(error, error_size, "IQ input is empty");
        return TX_IQ_EMPTY_FILE;
    }
    if ((byte_count & 1U) != 0) {
        txIqSetError(error, error_size,
            "IQ input has an odd number of bytes");
        return TX_IQ_ODD_BYTE_COUNT;
    }
    if (byte_count > SIZE_MAX / sizeof(*converted)) {
        txIqSetError(error, error_size, "IQ input is too large");
        return TX_IQ_TOO_LARGE;
    }

    converted = malloc(byte_count * sizeof(*converted));
    if (converted == NULL) {
        txIqSetError(error, error_size, "allocating sc16 IQ buffer failed");
        return TX_IQ_ALLOCATION_ERROR;
    }

    /* Q7-like signed bytes are promoted before multiplication. The exact
     * mapping is [-128,127] -> [-32768,32512], so every result fits int16_t
     * and every iq8s value is recoverable by division by 256. */
    for (j = 0; j < byte_count; j++)
        converted[j] = (int16_t)((int)input[j] * TX_IQ_SC16_SCALE);

    output->samples = converted;
    output->sample_count = byte_count / 2;
    if (error != NULL && error_size > 0) error[0] = '\0';
    return TX_IQ_OK;
}

enum txIqStatus txIqLoadIq8sFile(const char *path,
    struct txIqBuffer *output, char *error, size_t error_size)
{
    FILE *file;
    long file_size;
    size_t byte_count;
    int8_t *bytes = NULL;
    size_t bytes_read;
    enum txIqStatus status;

    if (path == NULL || path[0] == '\0' || output == NULL ||
        output->samples != NULL || output->sample_count != 0) {
        txIqSetError(error, error_size, "invalid IQ file argument");
        return TX_IQ_INVALID_ARGUMENT;
    }

    file = fopen(path, "rb");
    if (file == NULL) {
        txIqSetFileError(error, error_size, "opening IQ file", path);
        return TX_IQ_OPEN_ERROR;
    }
    if (fseek(file, 0, SEEK_END) != 0 || (file_size = ftell(file)) < 0 ||
        fseek(file, 0, SEEK_SET) != 0) {
        txIqSetFileError(error, error_size, "sizing IQ file", path);
        fclose(file);
        return TX_IQ_SEEK_ERROR;
    }
    if (file_size == 0) {
        txIqSetError(error, error_size, "IQ file is empty");
        fclose(file);
        return TX_IQ_EMPTY_FILE;
    }
    if ((file_size & 1L) != 0) {
        txIqSetError(error, error_size,
            "IQ file has an odd number of bytes");
        fclose(file);
        return TX_IQ_ODD_BYTE_COUNT;
    }
    if ((uintmax_t)file_size > (uintmax_t)SIZE_MAX ||
        (uintmax_t)file_size > (uintmax_t)(SIZE_MAX / sizeof(int16_t))) {
        txIqSetError(error, error_size, "IQ file is too large");
        fclose(file);
        return TX_IQ_TOO_LARGE;
    }
    byte_count = (size_t)file_size;
    bytes = malloc(byte_count);
    if (bytes == NULL) {
        txIqSetError(error, error_size, "allocating IQ file buffer failed");
        fclose(file);
        return TX_IQ_ALLOCATION_ERROR;
    }
    bytes_read = fread(bytes, 1, byte_count, file);
    if (bytes_read != byte_count) {
        if (ferror(file))
            txIqSetFileError(error, error_size, "reading IQ file", path);
        else
            txIqSetError(error, error_size,
                "IQ file ended before the expected byte count");
        free(bytes);
        fclose(file);
        return TX_IQ_READ_ERROR;
    }
    if (fclose(file) != 0) {
        txIqSetFileError(error, error_size, "closing IQ file", path);
        free(bytes);
        return TX_IQ_READ_ERROR;
    }

    status = txIqConvertIq8s(bytes, byte_count, output, error, error_size);
    free(bytes);
    return status;
}

enum txIqStatus txIqToDump1090U8(const struct txIqBuffer *input,
    uint8_t **output, size_t *byte_count, char *error, size_t error_size)
{
    size_t component_count;
    uint8_t *converted;
    size_t j;

    if (input == NULL || input->samples == NULL || input->sample_count == 0 ||
        output == NULL || byte_count == NULL || *output != NULL) {
        txIqSetError(error, error_size, "invalid sc16 conversion argument");
        return TX_IQ_INVALID_ARGUMENT;
    }
    if (input->sample_count > SIZE_MAX / 2) {
        txIqSetError(error, error_size, "sc16 IQ buffer is too large");
        return TX_IQ_TOO_LARGE;
    }
    component_count = input->sample_count * 2;
    converted = malloc(component_count);
    if (converted == NULL) {
        txIqSetError(error, error_size, "allocating u8 IQ buffer failed");
        return TX_IQ_ALLOCATION_ERROR;
    }

    for (j = 0; j < component_count; j++) {
        int value = input->samples[j] / TX_IQ_SC16_SCALE + 127;
        if (value < 0) value = 0;
        if (value > 255) value = 255;
        converted[j] = (uint8_t)value;
    }
    *output = converted;
    *byte_count = component_count;
    if (error != NULL && error_size > 0) error[0] = '\0';
    return TX_IQ_OK;
}

const char *txIqStatusName(enum txIqStatus status)
{
    switch (status) {
    case TX_IQ_OK: return "ok";
    case TX_IQ_INVALID_ARGUMENT: return "invalid-argument";
    case TX_IQ_OPEN_ERROR: return "open-error";
    case TX_IQ_SEEK_ERROR: return "seek-error";
    case TX_IQ_EMPTY_FILE: return "empty-file";
    case TX_IQ_ODD_BYTE_COUNT: return "odd-byte-count";
    case TX_IQ_TOO_LARGE: return "too-large";
    case TX_IQ_READ_ERROR: return "read-error";
    case TX_IQ_ALLOCATION_ERROR: return "allocation-error";
    }
    return "unknown";
}
