#define _POSIX_C_SOURCE 200809L

#include "adsb_tx.h"
#include "rx_group.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

static double nowSeconds(void)
{
    struct timespec now;

    assert(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
    return now.tv_sec + now.tv_nsec / 1000000000.0;
}

int main(void)
{
    struct adsbTxRequest request = {0};
    struct adsbTxResult result;
    struct rxGroup group = {0};
    struct timespec interval = {.tv_sec = 1, .tv_nsec = 0};
    char error[256];
    uint8_t unrelated[ADSB_TX_FRAME_BYTES];
    double first_finished, second_started;
    int n;

    request.icao = 0xABCDEF;
    request.type = ADSB_TX_AIRBORNE_POSITION;
    request.data.position.latitude = 12.34;
    request.data.position.longitude = 56.78;
    request.data.position.altitude_ft = 10000;
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, 1, 1, &result, error, sizeof(error)));
    memcpy(unrelated, result.frames[0], sizeof(unrelated));
    unrelated[1] ^= 1;
    for (n = 1; n <= 100; n++) {
        assert(rxGroupStart(&group, n, result.frames, result.frame_count));
        assert(!rxGroupStart(&group, n + 1, result.frames, result.frame_count));
        assert(rxGroupObserve(&group, unrelated) == -1);
        assert(!rxGroupReceivedAll(&group));
        assert(rxGroupObserve(&group, result.frames[0]) == 0);
        assert(!rxGroupReceivedAll(&group));
        assert(rxGroupObserve(&group, result.frames[1]) == 1);
        assert(rxGroupReceivedAll(&group));
        assert(group.received[0] == 1 && group.received[1] == 1);
        rxGroupComplete(&group, n, 1, nowSeconds());
        assert(rxGroupReady(&group, group.finished_at + 0.26, 0.25));
        rxGroupReset(&group);
    }
    first_finished = nowSeconds();
    printf("Mock position tasks: 100 separate Even/Odd groups\n");
    adsbTxResultFree(&result);

    /* The mock driver spaces complete task groups, never RF packets. */
    assert(nanosleep(&interval, NULL) == 0);
    second_started = nowSeconds();
    assert(second_started - first_finished >= 0.95);

    memset(&request, 0, sizeof(request));
    request.icao = 0xABCDEF;
    request.type = ADSB_TX_IDENTIFICATION;
    strcpy(request.data.identification.callsign, "TEST123");
    request.data.identification.category = 1;
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, 1, 1, &result, error, sizeof(error)));
    assert(rxGroupStart(&group, 101, result.frames, result.frame_count));
    assert(rxGroupObserve(&group, result.frames[0]) == 0);
    assert(rxGroupReceivedAll(&group));
    assert(group.received[0] == 1);
    rxGroupComplete(&group, 100, 1, nowSeconds());
    assert(!group.tx_done); /* A different task cannot complete this group. */
    rxGroupComplete(&group, 101, 1, nowSeconds());
    assert(!rxGroupReady(&group, group.finished_at + 0.25, 1.5));
    assert(rxGroupReady(&group, group.finished_at + 1.51, 1.5));
    assert(rxGroupReady(&group, group.finished_at + 0.26, 0.25));
    printf("Mock task 101 result: identification=%llu; interval=%.2f s\n",
        (unsigned long long)group.received[0],
        second_started - first_finished);
    adsbTxResultFree(&result);
    puts("Grouped ADS-B RX mock tests passed");
    return 0;
}
