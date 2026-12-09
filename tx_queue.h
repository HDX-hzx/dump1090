#ifndef DUMP1090_TX_QUEUE_H
#define DUMP1090_TX_QUEUE_H

#include <pthread.h>
#include <stddef.h>
#include <stdint.h>

#include "tx_iq.h"
#include "tx_worker.h"

#define TX_TASK_DESCRIPTION_SIZE 128
#define TX_TASK_PATH_SIZE 512
#define TX_TASK_QUEUE_MAX_DEPTH 16

struct txTask {
    uint64_t id;
    enum txWorkerSource source;
    uint64_t requested_samples;
    unsigned int test_duration_seconds;
    struct txIqBuffer iq;
    char description[TX_TASK_DESCRIPTION_SIZE];
    char iq_path[TX_TASK_PATH_SIZE];
    struct txTask *next;
};

struct txTaskQueue {
    pthread_mutex_t mutex;
    pthread_cond_t cond;
    struct txTask *head;
    struct txTask *tail;
    size_t depth;
    int accepting;
    int initialized;
};

int txTaskQueueInit(struct txTaskQueue *queue);
void txTaskQueueStop(struct txTaskQueue *queue);
void txTaskQueueDestroy(struct txTaskQueue *queue);

int txTaskQueuePushFile(struct txTaskQueue *queue, uint64_t id,
    struct txIqBuffer *iq, const char *description, const char *iq_path);
int txTaskQueuePushTimedFile(struct txTaskQueue *queue, uint64_t id,
    struct txIqBuffer *iq, const char *description, const char *iq_path,
    unsigned int duration_seconds);
int txTaskQueuePushZero(struct txTaskQueue *queue, uint64_t id,
    uint64_t requested_samples, const char *description);
int txTaskQueuePop(struct txTaskQueue *queue, struct txTask **task);
size_t txTaskQueueDepth(struct txTaskQueue *queue);
void txTaskFree(struct txTask *task);

#endif
