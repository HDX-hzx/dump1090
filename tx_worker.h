#ifndef DUMP1090_TX_WORKER_H
#define DUMP1090_TX_WORKER_H

#include <stddef.h>
#include <stdint.h>

#include "tx_async.h"

enum txWorkerMetadataKind {
    TX_WORKER_METADATA_PLAIN = 0,
    TX_WORKER_METADATA_SOB,
    TX_WORKER_METADATA_EOB
};

enum txWorkerResult {
    TX_WORKER_OK = 0,
    TX_WORKER_STOPPED,
    TX_WORKER_ERROR
};

enum txWorkerSource {
    TX_SOURCE_ZERO = 0,
    TX_SOURCE_FILE
};

struct txWorkerConfig {
    uint64_t requested_samples;
    enum txWorkerSource source;
    const int16_t *source_samples;
    size_t source_sample_count;
    double send_timeout;
    unsigned int max_consecutive_timeouts;
    double async_poll_timeout;
    double async_drain_timeout;
    double async_drain_seconds;
};

struct txWorkerOps {
    void *context;
    int (*max_num_samps)(void *context, size_t *max_samps);
    int (*send)(void *context, const int16_t *samples, size_t count,
        enum txWorkerMetadataKind metadata, double timeout, size_t *sent);
    enum uhdTxAsyncReadResult (*read_async)(
        void *context, double timeout, struct uhdTxStats *stats);
    int (*shutdown_requested)(void *context);
    double (*monotonic_seconds)(void *context);
};

enum txWorkerResult txWorkerRunFiniteBurst(const struct txWorkerConfig *config,
    const struct txWorkerOps *ops, struct uhdTxStats *stats);

#endif
