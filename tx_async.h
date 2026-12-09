#ifndef DUMP1090_TX_ASYNC_H
#define DUMP1090_TX_ASYNC_H

#include <stdbool.h>
#include <stdint.h>
#include <uhd.h>

struct uhdTxStats {
    uint64_t requested_samples;
    uint64_t sent_samples;
    uint64_t partial_sends;
    uint64_t timeouts;
    uint64_t underflows;
    uint64_t sequence_errors;
    uint64_t time_errors;
    uint64_t burst_acks;
    uint64_t unknown_events;
    uint64_t async_errors;
};   //TX统计结构

enum uhdTxAsyncReadResult {
    UHD_TX_ASYNC_API_ERROR = -1,
    UHD_TX_ASYNC_NO_EVENT = 0,
    UHD_TX_ASYNC_EVENT = 1
};

void uhdTxClassifyAsyncEvent(
    struct uhdTxStats *stats, uhd_async_metadata_event_code_t event_code);

enum uhdTxAsyncReadResult uhdTxAccountAsyncResult(
    struct uhdTxStats *stats, uhd_error receive_error, bool valid,
    uhd_error metadata_error,
    uhd_async_metadata_event_code_t event_code);

enum uhdTxAsyncReadResult uhdTxReadAsyncEvent(
    uhd_tx_streamer_handle streamer,
    uhd_async_metadata_handle *metadata,
    double timeout,
    struct uhdTxStats *stats);

#endif
