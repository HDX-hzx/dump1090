#include "tx_queue.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

int main(void)
{
    struct txTaskQueue queue;
    struct txIqBuffer iq;
    struct txTask *task = NULL;

    assert(txTaskQueueInit(&queue) == 0);
    txIqBufferInit(&iq);
    iq.samples = malloc(4 * sizeof(*iq.samples));
    assert(iq.samples != NULL);
    iq.sample_count = 2;
    iq.samples[0] = 1;
    iq.samples[1] = 2;
    iq.samples[2] = 3;
    iq.samples[3] = 4;

    assert(txTaskQueuePushFile(
        &queue, 7, &iq, "position ABCDEF", "tx_000007.iq8s"));
    assert(iq.samples == NULL);
    assert(txTaskQueuePushZero(&queue, 8, 10, "zero"));
    assert(txTaskQueueDepth(&queue) == 2);

    assert(txTaskQueuePop(&queue, &task));
    assert(task->id == 7);
    assert(task->source == TX_SOURCE_FILE);
    assert(task->requested_samples == 2);
    assert(task->test_duration_seconds == 0);
    assert(task->iq.samples[2] == 3);
    txTaskFree(task);

    iq.samples = malloc(4 * sizeof(*iq.samples));
    assert(iq.samples != NULL);
    iq.sample_count = 2;
    assert(txTaskQueuePushTimedFile(
        &queue, 9, &iq, "timed position", "tx_000009.iq8s", 5));
    assert(iq.samples == NULL);
    assert(txTaskQueuePop(&queue, &task));
    assert(task->id == 8);
    assert(task->source == TX_SOURCE_ZERO);
    assert(task->requested_samples == 10);
    txTaskFree(task);
    assert(txTaskQueuePop(&queue, &task));
    assert(task->id == 9);
    assert(task->test_duration_seconds == 5);
    assert(task->requested_samples == 2);
    txTaskFree(task);

    txTaskQueueStop(&queue);
    assert(!txTaskQueuePop(&queue, &task));
    assert(!txTaskQueuePushZero(&queue, 9, 1, "stopped"));
    txTaskQueueDestroy(&queue);
    puts("TX task FIFO ownership and shutdown tests passed");
    return 0;
}
