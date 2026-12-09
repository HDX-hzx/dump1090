#include "tx_worker.h"
#include "terminal_style.h"

#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

static int txWorkerIsStopping(const struct txWorkerOps *ops)
{
    return ops->shutdown_requested != NULL &&
        ops->shutdown_requested(ops->context);
}

static int txWorkerReadAsync(const struct txWorkerOps *ops, double timeout,
    struct uhdTxStats *stats)
{
    enum uhdTxAsyncReadResult result;

    if (ops->read_async == NULL) return 1;
    result = ops->read_async(ops->context, timeout, stats);
    return result != UHD_TX_ASYNC_API_ERROR;
}

static int txWorkerDrainAsync(const struct txWorkerConfig *config,
    const struct txWorkerOps *ops, struct uhdTxStats *stats)
{
    double deadline;

    if (ops->read_async == NULL || ops->monotonic_seconds == NULL) return 1;
    deadline = ops->monotonic_seconds(ops->context) +
        config->async_drain_seconds;
    while (stats->burst_acks == 0) {
        double remaining = deadline - ops->monotonic_seconds(ops->context);
        double timeout;
        enum uhdTxAsyncReadResult result;

        if (remaining <= 0) break;
        timeout = remaining < config->async_drain_timeout
            ? remaining : config->async_drain_timeout;
        if (txWorkerIsStopping(ops)) timeout = config->async_poll_timeout;
        result = ops->read_async(ops->context, timeout, stats);
        if (result == UHD_TX_ASYNC_API_ERROR) return 0;
        if (txWorkerIsStopping(ops) && result == UHD_TX_ASYNC_NO_EVENT) break;
    }
    return 1;
}

enum txWorkerResult txWorkerRunFiniteBurst(const struct txWorkerConfig *config,
    const struct txWorkerOps *ops, struct uhdTxStats *stats)
{
    size_t max_samps = 0;
    unsigned int consecutive_timeouts = 0;
    int16_t *zero_samples = NULL;
    const int16_t *eob_samples = NULL;
    int burst_started = 0;
    int async_polling = 1;
    enum txWorkerResult result = TX_WORKER_OK;

    stats->requested_samples = config->requested_samples;
    if (config->source == TX_SOURCE_FILE) {
        if (config->source_samples == NULL ||
            config->source_sample_count == 0 ||
            config->source_sample_count > SIZE_MAX / 2 ||
            config->requested_samples != config->source_sample_count) {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] Invalid FILE_IQ source or burst sample count mismatch.\n");
            return TX_WORKER_ERROR;
        }
        eob_samples = config->source_samples;
    } else if (config->source != TX_SOURCE_ZERO) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Invalid TX IQ source.\n");
        return TX_WORKER_ERROR;
    }
    if (ops->max_num_samps(ops->context, &max_samps) != 0) {
        return TX_WORKER_ERROR;
    }
    if (max_samps == 0 ||
        max_samps > SIZE_MAX / (2 * sizeof(*zero_samples))) {
        terminalPrint(stderr, TERM_RED, "[ERROR] UHD TX reported an invalid maximum packet size.\n");
        return TX_WORKER_ERROR;
    }
    if (config->source == TX_SOURCE_ZERO) {
        /* Preserve the accepted zero-IQ payload and packet-sized buffer. */
        zero_samples = calloc(max_samps * 2, sizeof(*zero_samples));
        if (zero_samples == NULL) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Out of memory allocating UHD TX buffer.\n");
            return TX_WORKER_ERROR;
        }
        eob_samples = zero_samples;
    }

    while (stats->sent_samples < stats->requested_samples) {
        uint64_t remaining;
        size_t request;
        size_t offset = 0;

        if (txWorkerIsStopping(ops)) {
            result = TX_WORKER_STOPPED;
            break;
        }
        remaining = stats->requested_samples - stats->sent_samples;
        request = remaining < max_samps ? (size_t)remaining : max_samps;

        while (offset < request) {
            size_t wanted;
            size_t sent_now = 0;
            enum txWorkerMetadataKind metadata;
            const int16_t *send_samples;

            if (txWorkerIsStopping(ops)) {
                result = TX_WORKER_STOPPED;
                goto finish_burst;
            }
            wanted = request - offset;
            metadata = stats->sent_samples == 0
                ? TX_WORKER_METADATA_SOB : TX_WORKER_METADATA_PLAIN;
            send_samples = config->source == TX_SOURCE_FILE
                ? config->source_samples + (size_t)stats->sent_samples * 2
                : zero_samples + offset * 2;
            if (ops->send(ops->context, send_samples, wanted,
                metadata, config->send_timeout, &sent_now) != 0) {
                result = TX_WORKER_ERROR;
                goto finish_burst;
            }
            if (sent_now > wanted) {
                terminalPrint(stderr, TERM_RED,
                    "[ERROR] UHD TX send returned invalid count %zu (requested %zu).\n",
                    sent_now, wanted);
                result = TX_WORKER_ERROR;
                goto finish_burst;
            }
            if (sent_now == 0) {
                stats->timeouts++;
                consecutive_timeouts++;
                if (consecutive_timeouts >=
                    config->max_consecutive_timeouts) {
                    terminalPrint(stderr, TERM_RED,
                        "[ERROR] UHD TX aborted after %u consecutive send timeouts.\n",
                        consecutive_timeouts);
                    result = TX_WORKER_ERROR;
                    goto finish_burst;
                }
                continue;
            }

            if (sent_now < wanted) stats->partial_sends++;
            consecutive_timeouts = 0;
            burst_started = 1;
            stats->sent_samples += sent_now;
            offset += sent_now;
            if (async_polling && !txWorkerReadAsync(
                ops, config->async_poll_timeout, stats)) {
                async_polling = 0;
                result = TX_WORKER_ERROR;
                goto finish_burst;
            }
        }
    }

finish_burst:
    if (burst_started) {
        size_t eob_sent = 0;

        if (ops->send(ops->context, eob_samples, 0, TX_WORKER_METADATA_EOB,
            config->send_timeout, &eob_sent) != 0) {
            result = TX_WORKER_ERROR;
        }
        if (async_polling && !txWorkerDrainAsync(config, ops, stats)) {
            result = TX_WORKER_ERROR;
        }
    }
    if (result == TX_WORKER_OK &&
        stats->sent_samples != stats->requested_samples) {
        result = TX_WORKER_ERROR;
    }
    free(zero_samples);
    return result;
}
