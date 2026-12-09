#include "lifecycle.h"

#include <errno.h>
#include <signal.h>
#include <string.h>

int modesLifecycleInit(struct modesLifecycle *lifecycle)
{
    int error;

    memset(lifecycle, 0, sizeof(*lifecycle));
    error = pthread_mutex_init(&lifecycle->mutex, NULL);
    if (error != 0) return error;
    error = pthread_cond_init(&lifecycle->tx_cond, NULL);
    if (error != 0) {
        pthread_mutex_destroy(&lifecycle->mutex);
        return error;
    }
    lifecycle->tx_accepting = 1;
    return 0;
}

void modesLifecycleDestroy(struct modesLifecycle *lifecycle)
{
    pthread_cond_destroy(&lifecycle->tx_cond);
    pthread_mutex_destroy(&lifecycle->mutex);
}

int modesLifecycleRequestShutdown(
    struct modesLifecycle *lifecycle, enum modesShutdownReason reason)
{
    int first_request;

    pthread_mutex_lock(&lifecycle->mutex);
    first_request = !lifecycle->shutdown_requested;
    if (first_request) {
        lifecycle->shutdown_requested = 1;
        lifecycle->reason = reason == MODES_SHUTDOWN_NONE
            ? MODES_SHUTDOWN_NORMAL : reason;
    }
    lifecycle->tx_accepting = 0;
    lifecycle->tx_task_pending = 0;
    pthread_cond_broadcast(&lifecycle->tx_cond);
    pthread_mutex_unlock(&lifecycle->mutex);
    return first_request;
}

int modesLifecycleShutdownRequested(struct modesLifecycle *lifecycle)
{
    int requested;

    pthread_mutex_lock(&lifecycle->mutex);
    requested = lifecycle->shutdown_requested;
    pthread_mutex_unlock(&lifecycle->mutex);
    return requested;
}

void modesLifecycleSetThreadStarted(
    struct modesLifecycle *lifecycle, enum modesThreadKind thread)
{
    pthread_mutex_lock(&lifecycle->mutex);
    lifecycle->thread_started[thread] = 1;
    if (lifecycle->thread_status[thread] == MODES_THREAD_NOT_STARTED)
        lifecycle->thread_status[thread] = MODES_THREAD_WAITING;
    pthread_mutex_unlock(&lifecycle->mutex);
}

void modesLifecycleSetThreadStatus(struct modesLifecycle *lifecycle,
    enum modesThreadKind thread, enum modesThreadStatus status)
{
    pthread_mutex_lock(&lifecycle->mutex);
    lifecycle->thread_status[thread] = status;
    pthread_mutex_unlock(&lifecycle->mutex);
}

int modesLifecycleClaimJoin(
    struct modesLifecycle *lifecycle, enum modesThreadKind thread)
{
    int claim;

    pthread_mutex_lock(&lifecycle->mutex);
    claim = lifecycle->thread_started[thread] &&
        !lifecycle->thread_joined[thread];
    if (claim) lifecycle->thread_joined[thread] = 1;
    pthread_mutex_unlock(&lifecycle->mutex);
    return claim;
}

int modesLifecycleQueueTxTask(struct modesLifecycle *lifecycle)
{
    int accepted;

    pthread_mutex_lock(&lifecycle->mutex);
    accepted = lifecycle->tx_accepting &&
        !lifecycle->shutdown_requested && !lifecycle->tx_task_pending;
    if (accepted) {
        lifecycle->tx_task_pending = 1;
        pthread_cond_signal(&lifecycle->tx_cond);
    }
    pthread_mutex_unlock(&lifecycle->mutex);
    return accepted;
}

int modesLifecycleWaitForTxTask(struct modesLifecycle *lifecycle)
{
    int have_task;

    pthread_mutex_lock(&lifecycle->mutex);
    while (!lifecycle->tx_task_pending &&
        !lifecycle->shutdown_requested) {
        pthread_cond_wait(&lifecycle->tx_cond, &lifecycle->mutex);
    }
    have_task = lifecycle->tx_task_pending &&
        !lifecycle->shutdown_requested;
    lifecycle->tx_task_pending = 0;
    pthread_mutex_unlock(&lifecycle->mutex);
    return have_task;
}

int modesLifecycleClaimCleanup(struct modesLifecycle *lifecycle)
{
    int claim;

    pthread_mutex_lock(&lifecycle->mutex);
    claim = !lifecycle->cleanup_claimed;
    lifecycle->cleanup_claimed = 1;
    pthread_mutex_unlock(&lifecycle->mutex);
    return claim;
}

void modesLifecycleSnapshot(struct modesLifecycle *lifecycle,
    struct modesLifecycleSnapshot *snapshot)
{
    pthread_mutex_lock(&lifecycle->mutex);
    snapshot->reason = lifecycle->reason;
    snapshot->rx_status = lifecycle->thread_status[MODES_THREAD_RX];
    snapshot->tx_status = lifecycle->thread_status[MODES_THREAD_TX];
    snapshot->shutdown_requested = lifecycle->shutdown_requested;
    snapshot->rx_started = lifecycle->thread_started[MODES_THREAD_RX];
    snapshot->tx_started = lifecycle->thread_started[MODES_THREAD_TX];
    snapshot->rx_joined = lifecycle->thread_joined[MODES_THREAD_RX];
    snapshot->tx_joined = lifecycle->thread_joined[MODES_THREAD_TX];
    snapshot->tx_accepting = lifecycle->tx_accepting;
    snapshot->tx_task_pending = lifecycle->tx_task_pending;
    pthread_mutex_unlock(&lifecycle->mutex);
}

const char *modesShutdownReasonName(enum modesShutdownReason reason)
{
    switch (reason) {
    case MODES_SHUTDOWN_NONE: return "none";
    case MODES_SHUTDOWN_NORMAL: return "normal";
    case MODES_SHUTDOWN_FILE_EOF: return "file-eof";
    case MODES_SHUTDOWN_SIGINT: return "SIGINT";
    case MODES_SHUTDOWN_SIGTERM: return "SIGTERM";
    case MODES_SHUTDOWN_INIT_ERROR: return "initialization-error";
    case MODES_SHUTDOWN_RX_THREAD_CREATE_ERROR:
        return "rx-thread-create-error";
    case MODES_SHUTDOWN_TX_THREAD_CREATE_ERROR:
        return "tx-thread-create-error";
    case MODES_SHUTDOWN_RX_ERROR: return "rx-error";
    case MODES_SHUTDOWN_TX_ERROR: return "tx-error";
    }
    return "unknown";
}

const char *modesThreadStatusName(enum modesThreadStatus status)
{
    switch (status) {
    case MODES_THREAD_NOT_STARTED: return "not-started";
    case MODES_THREAD_WAITING: return "waiting";
    case MODES_THREAD_RUNNING: return "running";
    case MODES_THREAD_STOPPED: return "stopped";
    case MODES_THREAD_FAILED: return "failed";
    }
    return "unknown";
}

enum modesShutdownReason modesShutdownReasonForSignal(int signal_number)
{
    if (signal_number == SIGINT) return MODES_SHUTDOWN_SIGINT;
    if (signal_number == SIGTERM) return MODES_SHUTDOWN_SIGTERM;
    return MODES_SHUTDOWN_NORMAL;
}
