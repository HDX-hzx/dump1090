#ifndef DUMP1090_RX_GROUP_H
#define DUMP1090_RX_GROUP_H

#include <stddef.h>
#include <stdint.h>

#include "adsb_tx.h"

/* Terminal-only bookkeeping for one interactive TX request. The TX FIFO and
 * waveform are owned elsewhere. */
struct rxGroup {
    uint64_t id;
    uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES];
    uint64_t received[ADSB_TX_MAX_FRAMES];
    size_t frame_count;
    int active;
    int tx_done;
    int tx_ok;
    double finished_at;
};

int rxGroupStart(struct rxGroup *group, uint64_t id,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count);
int rxGroupObserve(struct rxGroup *group,
    const uint8_t frame[ADSB_TX_FRAME_BYTES]);
int rxGroupReceivedAll(const struct rxGroup *group);
void rxGroupComplete(struct rxGroup *group, uint64_t id, int tx_ok,
    double finished_at);
int rxGroupReady(const struct rxGroup *group, double now,
    double settle_seconds);
void rxGroupReset(struct rxGroup *group);

#endif
