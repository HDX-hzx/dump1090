#include "tx_async.h"

void uhdTxClassifyAsyncEvent(    //事态分类
    struct uhdTxStats *stats, uhd_async_metadata_event_code_t event_code)
{
    switch (event_code) {
    case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW:
    case UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW_IN_PACKET:
        stats->underflows++;
        break;
    case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR:
    case UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR_IN_BURST:
        stats->sequence_errors++;
        break;
    case UHD_ASYNC_METADATA_EVENT_CODE_TIME_ERROR:
        stats->time_errors++;
        break;
    case UHD_ASYNC_METADATA_EVENT_CODE_BURST_ACK:
        stats->burst_acks++;
        break;
    default:
        stats->unknown_events++;
        break;
    }
}

enum uhdTxAsyncReadResult uhdTxAccountAsyncResult(   //三态处理结果
    struct uhdTxStats *stats,
    uhd_error receive_error,
    bool valid,
    uhd_error metadata_error,
    uhd_async_metadata_event_code_t event_code)
{
    if (receive_error != UHD_ERROR_NONE) {
        stats->async_errors++;
        return UHD_TX_ASYNC_API_ERROR;
    }
    if (!valid) return UHD_TX_ASYNC_NO_EVENT;
    if (metadata_error != UHD_ERROR_NONE) {
        stats->async_errors++;
        return UHD_TX_ASYNC_API_ERROR;
    }

    uhdTxClassifyAsyncEvent(stats, event_code);
    return UHD_TX_ASYNC_EVENT;
}

enum uhdTxAsyncReadResult uhdTxReadAsyncEvent(   //UHD C API异步读取
    uhd_tx_streamer_handle streamer,
    uhd_async_metadata_handle *metadata,
    double timeout,
    struct uhdTxStats *stats)
{
    bool valid = false;
    uhd_async_metadata_event_code_t event_code =
        UHD_ASYNC_METADATA_EVENT_CODE_BURST_ACK;
    uhd_error receive_error;
    uhd_error metadata_error = UHD_ERROR_NONE;

    receive_error = uhd_tx_streamer_recv_async_msg(
        streamer, metadata, timeout, &valid);
    if (receive_error == UHD_ERROR_NONE && valid) {
        metadata_error = uhd_async_metadata_event_code(
            *metadata, &event_code);
    }

    return uhdTxAccountAsyncResult(stats, receive_error, valid,
        metadata_error, event_code);
}
