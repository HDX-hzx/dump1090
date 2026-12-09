#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "tx_iq.h"
#include "tx_worker.h"

enum mockSendMode {
    MOCK_SEND_ALL = 0,
    MOCK_SEND_PARTIAL,
    MOCK_SEND_TIMEOUT
};

struct mockBackend {
    enum mockSendMode mode;
    size_t max_samps;
    int16_t *received;
    size_t capacity;
    size_t received_samples;
    uint64_t requested_samples;
    uint64_t accepted_samples;
    uint64_t partial_sends;
    uint64_t timeouts;
    unsigned int send_calls;
    unsigned int sob_calls;
    unsigned int eob_calls;
    unsigned int ack_eob_calls;
    double now;
};

static void writeAll(int fd, const void *data, size_t length)
{
    const uint8_t *bytes = data;

    while (length > 0) {
        ssize_t written = write(fd, bytes, length);
        if (written < 0 && errno == EINTR) continue;
        assert(written > 0);
        bytes += written;
        length -= (size_t)written;
    }
}

static void makeTempFile(const void *data, size_t length, char path[64])
{
    int fd;

    strcpy(path, "/tmp/dump1090-worker-iq-XXXXXX");
    fd = mkstemp(path);
    assert(fd >= 0);
    if (length > 0) writeAll(fd, data, length);
    assert(close(fd) == 0);
}

static int mockMaxNumSamps(void *context, size_t *max_samps)
{
    struct mockBackend *mock = context;

    *max_samps = mock->max_samps;
    return 0;
}

static int mockSend(void *context, const int16_t *samples, size_t count,
    enum txWorkerMetadataKind metadata, double timeout, size_t *sent)
{
    struct mockBackend *mock = context;

    (void)timeout;
    if (metadata == TX_WORKER_METADATA_EOB) {
        assert(count == 0);
        mock->eob_calls++;
        *sent = 0;
        return 0;
    }

    mock->send_calls++;
    mock->requested_samples += count;
    if (metadata == TX_WORKER_METADATA_SOB) mock->sob_calls++;
    if (mock->mode == MOCK_SEND_TIMEOUT) {
        mock->timeouts++;
        *sent = 0;
        return 0;
    }

    *sent = mock->mode == MOCK_SEND_PARTIAL && count > 1
        ? count / 2 : count;
    if (*sent < count) mock->partial_sends++;
    if (mock->received_samples + *sent > mock->capacity) return -1;
    memcpy(mock->received + mock->received_samples * 2, samples,
        *sent * 2 * sizeof(*samples));
    mock->received_samples += *sent;
    mock->accepted_samples += *sent;
    return 0;
}

static enum uhdTxAsyncReadResult mockReadAsync(
    void *context, double timeout, struct uhdTxStats *stats)
{
    struct mockBackend *mock = context;

    mock->now += timeout;
    if (mock->eob_calls > mock->ack_eob_calls) {
        mock->ack_eob_calls = mock->eob_calls;
        stats->burst_acks++;
        return UHD_TX_ASYNC_EVENT;
    }
    return UHD_TX_ASYNC_NO_EVENT;
}

static int mockShutdownRequested(void *context)
{
    (void)context;
    return 0;
}

static double mockMonotonicSeconds(void *context)
{
    return ((struct mockBackend *)context)->now;
}

static enum txWorkerResult runMockBurst(struct mockBackend *mock,
    enum txWorkerSource source, const int16_t *samples,
    size_t sample_count, uint64_t requested, struct uhdTxStats *stats)
{
    const struct txWorkerConfig config = {
        .requested_samples = requested,
        .source = source,
        .source_samples = samples,
        .source_sample_count = sample_count,
        .send_timeout = 1.0,
        .max_consecutive_timeouts = 3,
        .async_poll_timeout = 0.0,
        .async_drain_timeout = 0.05,
        .async_drain_seconds = 0.5
    };
    const struct txWorkerOps ops = {
        .context = mock,
        .max_num_samps = mockMaxNumSamps,
        .send = mockSend,
        .read_async = mockReadAsync,
        .shutdown_requested = mockShutdownRequested,
        .monotonic_seconds = mockMonotonicSeconds
    };

    memset(stats, 0, sizeof(*stats));
    return txWorkerRunFiniteBurst(&config, &ops, stats);
}

static void initMock(struct mockBackend *mock, enum mockSendMode mode,
    size_t max_samps, size_t capacity)
{
    memset(mock, 0, sizeof(*mock));
    mock->mode = mode;
    mock->max_samps = max_samps;
    mock->capacity = capacity;
    mock->received = calloc(capacity * 2, sizeof(*mock->received));
    assert(mock->received != NULL);
}

static void testZeroSource(void)
{
    struct mockBackend mock;
    struct uhdTxStats stats;
    size_t j;

    initMock(&mock, MOCK_SEND_ALL, 4, 10);
    assert(runMockBurst(&mock, TX_SOURCE_ZERO, NULL, 0, 10, &stats) ==
        TX_WORKER_OK);
    assert(stats.requested_samples == 10 && stats.sent_samples == 10);
    assert(mock.requested_samples == 10 && mock.accepted_samples == 10);
    assert(mock.received_samples == 10);
    assert(mock.sob_calls == 1 && mock.eob_calls == 1);
    for (j = 0; j < mock.received_samples * 2; j++)
        assert(mock.received[j] == 0);
    free(mock.received);
}

static void testFileSourcePartialAndOwnership(void)
{
    const int8_t iq8s[] = {
        -128, 127, -20, 30, 1, -1, 50, -60,
        70, -80, 90, -100, 110, -120, 0, 5
    };
    struct txIqBuffer iq;
    struct mockBackend mock;
    struct uhdTxStats stats;
    char path[64];
    char error[128];
    int16_t *owned_samples;

    makeTempFile(iq8s, sizeof(iq8s), path);
    txIqBufferInit(&iq);
    assert(txIqLoadIq8sFile(path, &iq, error, sizeof(error)) == TX_IQ_OK);
    assert(iq.sample_count == sizeof(iq8s) / 2);
    assert(iq.samples[0] == -32768 && iq.samples[1] == 32512);
    assert(iq.samples[2] == -5120 && iq.samples[3] == 7680);
    owned_samples = iq.samples;

    initMock(&mock, MOCK_SEND_PARTIAL, 5, iq.sample_count);
    assert(runMockBurst(&mock, TX_SOURCE_FILE, iq.samples, iq.sample_count,
        iq.sample_count, &stats) == TX_WORKER_OK);
    assert(stats.sent_samples == iq.sample_count);
    assert(stats.partial_sends > 0 && mock.partial_sends > 0);
    assert(mock.received_samples == iq.sample_count);
    assert(mock.accepted_samples == iq.sample_count);
    assert(mock.requested_samples > mock.accepted_samples);
    assert(mock.partial_sends == stats.partial_sends);
    assert(mock.sob_calls == 1 && mock.eob_calls == 1);
    assert(memcmp(mock.received, iq.samples,
        iq.sample_count * 2 * sizeof(*iq.samples)) == 0);
    assert(iq.samples == owned_samples); /* Worker borrowed, never replaced it. */

    free(mock.received);
    txIqBufferFree(&iq);
    assert(iq.samples == NULL && iq.sample_count == 0);
    txIqBufferFree(&iq); /* Ownership release remains idempotent. */
    assert(unlink(path) == 0);
}

static void testFileMismatchAndTimeout(void)
{
    const int8_t iq8s[] = {1, 2, 3, 4, 5, 6, 7, 8};
    struct txIqBuffer iq;
    struct mockBackend mock;
    struct uhdTxStats stats;
    char error[128];

    txIqBufferInit(&iq);
    assert(txIqConvertIq8s(iq8s, sizeof(iq8s), &iq,
        error, sizeof(error)) == TX_IQ_OK);

    initMock(&mock, MOCK_SEND_ALL, 4, iq.sample_count);
    assert(runMockBurst(&mock, TX_SOURCE_FILE, iq.samples, iq.sample_count,
        iq.sample_count - 1, &stats) == TX_WORKER_ERROR);
    assert(mock.send_calls == 0 && mock.eob_calls == 0);
    free(mock.received);

    initMock(&mock, MOCK_SEND_TIMEOUT, 4, iq.sample_count);
    assert(runMockBurst(&mock, TX_SOURCE_FILE, iq.samples, iq.sample_count,
        iq.sample_count, &stats) == TX_WORKER_ERROR);
    assert(mock.requested_samples > 0);
    assert(stats.timeouts == 3 && mock.timeouts == 3);
    assert(mock.send_calls == 3 && mock.accepted_samples == 0);
    assert(mock.eob_calls == 0);
    free(mock.received);
    txIqBufferFree(&iq);
}

static void testRepeatedFiniteBursts(void)
{
    const int8_t iq8s[] = {1, 2, 3, 4, 5, 6, 7, 8};
    struct txIqBuffer iq;
    struct mockBackend mock;
    struct uhdTxStats stats;
    char error[128];
    size_t burst;

    txIqBufferInit(&iq);
    assert(txIqConvertIq8s(iq8s, sizeof(iq8s), &iq,
        error, sizeof(error)) == TX_IQ_OK);
    initMock(&mock, MOCK_SEND_ALL, 3, iq.sample_count * 3);
    for (burst = 0; burst < 3; burst++) {
        assert(runMockBurst(&mock, TX_SOURCE_FILE, iq.samples,
            iq.sample_count, iq.sample_count, &stats) == TX_WORKER_OK);
        assert(stats.sent_samples == iq.sample_count);
        assert(stats.burst_acks == 1);
        assert(memcmp(mock.received + burst * iq.sample_count * 2,
            iq.samples, iq.sample_count * 2 * sizeof(*iq.samples)) == 0);
    }
    assert(mock.sob_calls == 3 && mock.eob_calls == 3);
    assert(mock.accepted_samples == iq.sample_count * 3);
    free(mock.received);
    txIqBufferFree(&iq);
}

static void testFileErrors(void)
{
    const int8_t odd[] = {1, 2, 3};
    struct txIqBuffer iq;
    char empty_path[64];
    char odd_path[64];
    char error[128];

    txIqBufferInit(&iq);
    assert(txIqLoadIq8sFile("/tmp/no-such-worker-iq", &iq,
        error, sizeof(error)) == TX_IQ_OPEN_ERROR);
    makeTempFile(NULL, 0, empty_path);
    assert(txIqLoadIq8sFile(empty_path, &iq,
        error, sizeof(error)) == TX_IQ_EMPTY_FILE);
    makeTempFile(odd, sizeof(odd), odd_path);
    assert(txIqLoadIq8sFile(odd_path, &iq,
        error, sizeof(error)) == TX_IQ_ODD_BYTE_COUNT);
    assert(iq.samples == NULL && iq.sample_count == 0);
    assert(unlink(empty_path) == 0);
    assert(unlink(odd_path) == 0);
}

int main(void)
{
    testZeroSource();
    testFileSourcePartialAndOwnership();
    testFileMismatchAndTimeout();
    testRepeatedFiniteBursts();
    testFileErrors();
    puts("TX source to Mock Backend integration tests passed");
    return 0;
}
