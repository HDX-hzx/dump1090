#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "tx_async.h"

static void expectEvent(uhd_async_metadata_event_code_t event_code,
    uint64_t underflows, uint64_t sequence_errors, uint64_t time_errors,
    uint64_t burst_acks, uint64_t unknown_events)
{
    struct uhdTxStats stats;

    memset(&stats, 0, sizeof(stats));
    assert(uhdTxAccountAsyncResult(&stats, UHD_ERROR_NONE, true,
        UHD_ERROR_NONE, event_code) == UHD_TX_ASYNC_EVENT);
    assert(stats.underflows == underflows);
    assert(stats.sequence_errors == sequence_errors);
    assert(stats.time_errors == time_errors);
    assert(stats.burst_acks == burst_acks);
    assert(stats.unknown_events == unknown_events);
    assert(stats.async_errors == 0);
}

int main(void)
{
    struct uhdTxStats stats;

    expectEvent(UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW, 1, 0, 0, 0, 0);
    expectEvent(
        UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW_IN_PACKET, 1, 0, 0, 0, 0);
    expectEvent(UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR, 0, 1, 0, 0, 0);
    expectEvent(
        UHD_ASYNC_METADATA_EVENT_CODE_SEQ_ERROR_IN_BURST, 0, 1, 0, 0, 0);
    expectEvent(UHD_ASYNC_METADATA_EVENT_CODE_TIME_ERROR, 0, 0, 1, 0, 0);
    expectEvent(UHD_ASYNC_METADATA_EVENT_CODE_BURST_ACK, 0, 0, 0, 1, 0);
    expectEvent(UHD_ASYNC_METADATA_EVENT_CODE_USER_PAYLOAD, 0, 0, 0, 0, 1);
    expectEvent((uhd_async_metadata_event_code_t)0x80, 0, 0, 0, 0, 1);

    memset(&stats, 0, sizeof(stats));
    assert(uhdTxAccountAsyncResult(&stats, UHD_ERROR_NONE, false,
        UHD_ERROR_NONE, UHD_ASYNC_METADATA_EVENT_CODE_UNDERFLOW) ==
        UHD_TX_ASYNC_NO_EVENT);
    assert(stats.underflows == 0);
    assert(stats.async_errors == 0);

    memset(&stats, 0, sizeof(stats));
    assert(uhdTxAccountAsyncResult(&stats, UHD_ERROR_RUNTIME, false,
        UHD_ERROR_NONE, UHD_ASYNC_METADATA_EVENT_CODE_BURST_ACK) ==
        UHD_TX_ASYNC_API_ERROR);
    assert(stats.burst_acks == 0);
    assert(stats.async_errors == 1);

    memset(&stats, 0, sizeof(stats));
    assert(uhdTxAccountAsyncResult(&stats, UHD_ERROR_NONE, true,
        UHD_ERROR_RUNTIME, UHD_ASYNC_METADATA_EVENT_CODE_BURST_ACK) ==
        UHD_TX_ASYNC_API_ERROR);
    assert(stats.burst_acks == 0);
    assert(stats.async_errors == 1);

    puts("TX async metadata classification tests passed");
    return 0;
}
