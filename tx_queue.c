#include "tx_queue.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static void copyText(char *output, size_t output_size, const char *input)
{
    if (output_size == 0) return;
    snprintf(output, output_size, "%s", input != NULL ? input : "");
}

int txTaskQueueInit(struct txTaskQueue *queue)
{
    int error;

    if (queue == NULL) return -1;
    memset(queue, 0, sizeof(*queue));
    error = pthread_mutex_init(&queue->mutex, NULL);
    if (error != 0) return error;
    error = pthread_cond_init(&queue->cond, NULL);
    if (error != 0) {
        pthread_mutex_destroy(&queue->mutex);
        return error;
    }
    queue->accepting = 1;
    queue->initialized = 1;
    return 0;
}

void txTaskFree(struct txTask *task)
{
    if (task == NULL) return;
    txIqBufferFree(&task->iq);
    free(task);
}

void txTaskQueueStop(struct txTaskQueue *queue)
{
    if (queue == NULL || !queue->initialized) return;
    pthread_mutex_lock(&queue->mutex);
    queue->accepting = 0;
    pthread_cond_broadcast(&queue->cond);
    pthread_mutex_unlock(&queue->mutex);
}

void txTaskQueueDestroy(struct txTaskQueue *queue)
{
    struct txTask *task;

    if (queue == NULL || !queue->initialized) return;
    txTaskQueueStop(queue);
    pthread_mutex_lock(&queue->mutex);
    task = queue->head;
    queue->head = queue->tail = NULL;
    queue->depth = 0;
    pthread_mutex_unlock(&queue->mutex);
    while (task != NULL) {
        struct txTask *next = task->next;
        txTaskFree(task);
        task = next;
    }
    pthread_cond_destroy(&queue->cond);
    pthread_mutex_destroy(&queue->mutex);
    memset(queue, 0, sizeof(*queue));
}

static int pushTask(struct txTaskQueue *queue, struct txTask *task)
{
    int accepted;

    if (queue == NULL || task == NULL || !queue->initialized) return 0;
    pthread_mutex_lock(&queue->mutex);
    accepted = queue->accepting &&
        queue->depth < TX_TASK_QUEUE_MAX_DEPTH;
    if (accepted) {
        task->next = NULL;
        if (queue->tail != NULL)
            queue->tail->next = task;
        else
            queue->head = task;
        queue->tail = task;
        queue->depth++;
        pthread_cond_signal(&queue->cond);
    }
    pthread_mutex_unlock(&queue->mutex);
    return accepted;
}

int txTaskQueuePushTimedFile(struct txTaskQueue *queue, uint64_t id,
    struct txIqBuffer *iq, const char *description, const char *iq_path,
    unsigned int duration_seconds)
{
    struct txTask *task;

    if (iq == NULL || iq->samples == NULL || iq->sample_count == 0)
        return 0;
    task = calloc(1, sizeof(*task));
    if (task == NULL) return 0;
    task->id = id;
    task->source = TX_SOURCE_FILE;
    task->requested_samples = iq->sample_count;
    task->test_duration_seconds = duration_seconds;
    task->iq = *iq;
    copyText(task->description, sizeof(task->description), description);
    copyText(task->iq_path, sizeof(task->iq_path), iq_path);
    if (!pushTask(queue, task)) {
        task->iq.samples = NULL;
        task->iq.sample_count = 0;
        free(task);
        return 0;
    }
    txIqBufferInit(iq);
    return 1;
}

int txTaskQueuePushFile(struct txTaskQueue *queue, uint64_t id,
    struct txIqBuffer *iq, const char *description, const char *iq_path)
{
    return txTaskQueuePushTimedFile(queue, id, iq, description, iq_path, 0);
}

int txTaskQueuePushZero(struct txTaskQueue *queue, uint64_t id,
    uint64_t requested_samples, const char *description)
{
    struct txTask *task;

    if (requested_samples == 0) return 0;
    task = calloc(1, sizeof(*task));
    if (task == NULL) return 0;
    task->id = id;
    task->source = TX_SOURCE_ZERO;
    task->requested_samples = requested_samples;
    txIqBufferInit(&task->iq);
    copyText(task->description, sizeof(task->description), description);
    if (!pushTask(queue, task)) {
        free(task);
        return 0;
    }
    return 1;
}

int txTaskQueuePop(struct txTaskQueue *queue, struct txTask **task)
{
    if (queue == NULL || task == NULL || !queue->initialized) return 0;
    *task = NULL;
    pthread_mutex_lock(&queue->mutex);
    while (queue->head == NULL && queue->accepting)
        pthread_cond_wait(&queue->cond, &queue->mutex);
    if (queue->accepting && queue->head != NULL) {
        *task = queue->head;
        queue->head = (*task)->next;
        if (queue->head == NULL) queue->tail = NULL;
        queue->depth--;
        (*task)->next = NULL;
    }
    pthread_mutex_unlock(&queue->mutex);
    return *task != NULL;
}

size_t txTaskQueueDepth(struct txTaskQueue *queue)
{
    size_t depth = 0;

    if (queue == NULL || !queue->initialized) return 0;
    pthread_mutex_lock(&queue->mutex);
    depth = queue->depth;
    pthread_mutex_unlock(&queue->mutex);
    return depth;
}
