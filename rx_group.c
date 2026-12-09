#include "rx_group.h"

#include <string.h>

int rxGroupStart(struct rxGroup *group, uint64_t id,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count)
{
    if (group == NULL || frames == NULL || group->active ||
        frame_count == 0 || frame_count > ADSB_TX_MAX_FRAMES) return 0;
    memset(group, 0, sizeof(*group));
    group->id = id;
    group->frame_count = frame_count;
    memcpy(group->frames, frames, frame_count * ADSB_TX_FRAME_BYTES);
    group->active = 1;
    return 1;
}

int rxGroupObserve(struct rxGroup *group,
    const uint8_t frame[ADSB_TX_FRAME_BYTES])
{
    size_t j;

    if (group == NULL || !group->active || frame == NULL) return -1;
    for (j = 0; j < group->frame_count; j++) {
        if (memcmp(group->frames[j], frame, ADSB_TX_FRAME_BYTES) == 0) {
            group->received[j]++;
            return (int)j;
        }
    }
    return -1;
}

int rxGroupReceivedAll(const struct rxGroup *group)
{
    size_t j;

    if (group == NULL || !group->active || group->frame_count == 0)
        return 0;
    for (j = 0; j < group->frame_count; j++)
        if (group->received[j] == 0) return 0;
    return 1;
}

void rxGroupComplete(struct rxGroup *group, uint64_t id, int tx_ok,
    double finished_at)
{
    if (group == NULL || !group->active || group->id != id) return;
    group->tx_done = 1;
    group->tx_ok = tx_ok;
    group->finished_at = finished_at;
}

int rxGroupReady(const struct rxGroup *group, double now,
    double settle_seconds)
{
    return group != NULL && group->active && group->tx_done &&
        now - group->finished_at >= settle_seconds;
}

void rxGroupReset(struct rxGroup *group)
{
    if (group != NULL) memset(group, 0, sizeof(*group));
}
