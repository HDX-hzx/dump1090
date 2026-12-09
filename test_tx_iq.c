#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tx_iq.h"

static void writeAll(int fd, const void *data, size_t length)
{
    const uint8_t *bytes = data;

    while (length > 0) {
        ssize_t written = write(fd, bytes, length);
        assert(written > 0);
        bytes += written;
        length -= (size_t)written;
    }
}

static void makeTempFile(const void *data, size_t length, char path[64])
{
    int fd;

    strcpy(path, "/tmp/dump1090-tx-iq-XXXXXX");
    fd = mkstemp(path);
    assert(fd >= 0);
    if (length > 0) writeAll(fd, data, length);
    assert(close(fd) == 0);
}

static void testDirectConversion(void)
{
    const int8_t input[] = {-128, -127, 0, 1, 126, 127};
    const int16_t expected_sc16[] = {
        -32768, -32512, 0, 256, 32256, 32512
    };
    const uint8_t expected_u8[] = {0, 0, 127, 128, 253, 254};
    struct txIqBuffer buffer;
    uint8_t *u8 = NULL;
    size_t u8_size = 0;
    char error[128];

    txIqBufferInit(&buffer);
    assert(txIqConvertIq8s(input, sizeof(input), &buffer,
        error, sizeof(error)) == TX_IQ_OK);
    assert(error[0] == '\0');
    assert(buffer.sample_count == 3);
    assert(memcmp(buffer.samples, expected_sc16,
        sizeof(expected_sc16)) == 0);

    assert(txIqToDump1090U8(&buffer, &u8, &u8_size,
        error, sizeof(error)) == TX_IQ_OK);
    assert(u8_size == sizeof(input));
    assert(memcmp(u8, expected_u8, sizeof(expected_u8)) == 0);
    free(u8);

    txIqBufferFree(&buffer);
    assert(buffer.samples == NULL);
    assert(buffer.sample_count == 0);
    txIqBufferFree(&buffer); /* Repeated release remains safe. */
}

static void testNormalFileAndIqOrder(void)
{
    const int8_t input[] = {10, -20, 30, -40};
    struct txIqBuffer buffer;
    char path[64];
    char error[128];

    makeTempFile(input, sizeof(input), path);
    txIqBufferInit(&buffer);
    assert(txIqLoadIq8sFile(path, &buffer,
        error, sizeof(error)) == TX_IQ_OK);
    assert(buffer.sample_count == 2);
    assert(buffer.samples[0] == 10 * 256);  /* I0 */
    assert(buffer.samples[1] == -20 * 256); /* Q0 */
    assert(buffer.samples[2] == 30 * 256);  /* I1 */
    assert(buffer.samples[3] == -40 * 256); /* Q1 */
    txIqBufferFree(&buffer);
    assert(unlink(path) == 0);
}

static void testRejectedFiles(void)
{
    const int8_t odd[] = {1, 2, 3};
    struct txIqBuffer buffer;
    char empty_path[64];
    char odd_path[64];
    char error[128];

    makeTempFile(NULL, 0, empty_path);
    txIqBufferInit(&buffer);
    assert(txIqLoadIq8sFile(empty_path, &buffer,
        error, sizeof(error)) == TX_IQ_EMPTY_FILE);
    assert(buffer.samples == NULL && buffer.sample_count == 0);
    assert(strstr(error, "empty") != NULL);
    assert(unlink(empty_path) == 0);

    makeTempFile(odd, sizeof(odd), odd_path);
    assert(txIqLoadIq8sFile(odd_path, &buffer,
        error, sizeof(error)) == TX_IQ_ODD_BYTE_COUNT);
    assert(buffer.samples == NULL && buffer.sample_count == 0);
    assert(strstr(error, "odd") != NULL);
    assert(unlink(odd_path) == 0);

    assert(txIqLoadIq8sFile("/tmp/dump1090-no-such-iq-file", &buffer,
        error, sizeof(error)) == TX_IQ_OPEN_ERROR);
    assert(buffer.samples == NULL && buffer.sample_count == 0);
    assert(strstr(error, "opening") != NULL);
}

static void testInvalidArguments(void)
{
    const int8_t input[] = {1, 2};
    struct txIqBuffer buffer;
    char error[128];

    txIqBufferInit(&buffer);
    assert(txIqConvertIq8s(input, 0, &buffer,
        error, sizeof(error)) == TX_IQ_EMPTY_FILE);
    assert(txIqConvertIq8s(input, 1, &buffer,
        error, sizeof(error)) == TX_IQ_ODD_BYTE_COUNT);
    assert(txIqConvertIq8s(NULL, sizeof(input), &buffer,
        error, sizeof(error)) == TX_IQ_INVALID_ARGUMENT);
    assert(strcmp(txIqStatusName(TX_IQ_READ_ERROR), "read-error") == 0);
}

int main(void)
{
    testDirectConversion();
    testNormalFileAndIqOrder();
    testRejectedFiles();
    testInvalidArguments();
    puts("TX IQ file and conversion tests passed");
    return 0;
}
