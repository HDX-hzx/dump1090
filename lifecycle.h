#ifndef DUMP1090_LIFECYCLE_H
#define DUMP1090_LIFECYCLE_H

#include <pthread.h>

enum modesShutdownReason {
    MODES_SHUTDOWN_NONE = 0,
    MODES_SHUTDOWN_NORMAL,
    MODES_SHUTDOWN_FILE_EOF,
    MODES_SHUTDOWN_SIGINT,
    MODES_SHUTDOWN_SIGTERM,
    MODES_SHUTDOWN_INIT_ERROR,
    MODES_SHUTDOWN_RX_THREAD_CREATE_ERROR,
    MODES_SHUTDOWN_TX_THREAD_CREATE_ERROR,
    MODES_SHUTDOWN_RX_ERROR,
    MODES_SHUTDOWN_TX_ERROR
};

enum modesThreadKind {
    MODES_THREAD_RX = 0,
    MODES_THREAD_TX = 1
};

enum modesThreadStatus {
    MODES_THREAD_NOT_STARTED = 0,
    MODES_THREAD_WAITING,
    MODES_THREAD_RUNNING,
    MODES_THREAD_STOPPED,
    MODES_THREAD_FAILED
};

struct modesLifecycleSnapshot {
    enum modesShutdownReason reason;
    enum modesThreadStatus rx_status;
    enum modesThreadStatus tx_status;
    int shutdown_requested;
    int rx_started;
    int tx_started;
    int rx_joined;
    int tx_joined;
    int tx_accepting;
    int tx_task_pending;
};

struct modesLifecycle {
    pthread_mutex_t mutex;
    pthread_cond_t tx_cond;
    enum modesShutdownReason reason;
    enum modesThreadStatus thread_status[2];
    int shutdown_requested;
    int thread_started[2];
    int thread_joined[2];
    int tx_accepting;
    int tx_task_pending;
    int cleanup_claimed;
};

int modesLifecycleInit(struct modesLifecycle *lifecycle);
void modesLifecycleDestroy(struct modesLifecycle *lifecycle);
int modesLifecycleRequestShutdown(
    struct modesLifecycle *lifecycle, enum modesShutdownReason reason);
int modesLifecycleShutdownRequested(struct modesLifecycle *lifecycle);
void modesLifecycleSetThreadStarted(
    struct modesLifecycle *lifecycle, enum modesThreadKind thread);
void modesLifecycleSetThreadStatus(struct modesLifecycle *lifecycle,
    enum modesThreadKind thread, enum modesThreadStatus status);
int modesLifecycleClaimJoin(
    struct modesLifecycle *lifecycle, enum modesThreadKind thread);
int modesLifecycleQueueTxTask(struct modesLifecycle *lifecycle);
int modesLifecycleWaitForTxTask(struct modesLifecycle *lifecycle);
int modesLifecycleClaimCleanup(struct modesLifecycle *lifecycle);
void modesLifecycleSnapshot(struct modesLifecycle *lifecycle,
    struct modesLifecycleSnapshot *snapshot);
const char *modesShutdownReasonName(enum modesShutdownReason reason);
const char *modesThreadStatusName(enum modesThreadStatus status);
enum modesShutdownReason modesShutdownReasonForSignal(int signal_number);

#endif
