#include <assert.h>
#include <pthread.h>
#include <signal.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#include "lifecycle.h"
#include "tx_worker.h"

struct waiterContext {
    struct modesLifecycle *lifecycle;
    int received_task;
};

static void *waitForTask(void *arg)
{
    struct waiterContext *context = arg;

    context->received_task = modesLifecycleWaitForTxTask(context->lifecycle);
    return NULL;
}

static void testLifecycleScenarios(void)
{
    struct modesLifecycle lifecycle;
    struct modesLifecycleSnapshot snapshot;
    struct waiterContext waiter = {0};
    pthread_t thread;

    assert(modesLifecycleInit(&lifecycle) == 0);
    modesLifecycleSnapshot(&lifecycle, &snapshot);
    assert(!snapshot.shutdown_requested);       /* RX-only / TX disabled. */
    assert(snapshot.rx_status == MODES_THREAD_NOT_STARTED);
    assert(snapshot.tx_status == MODES_THREAD_NOT_STARTED);

    /* A configuration-only TX has no queued burst and no worker to join. */
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));

    /* A TX worker blocked waiting for work must wake on shutdown. */
    modesLifecycleSetThreadStarted(&lifecycle, MODES_THREAD_TX);
    waiter.lifecycle = &lifecycle;
    assert(pthread_create(&thread, NULL, waitForTask, &waiter) == 0);
    usleep(10000);
    assert(modesLifecycleRequestShutdown(
        &lifecycle, MODES_SHUTDOWN_SIGINT));
    assert(pthread_join(thread, NULL) == 0);
    assert(!waiter.received_task);

    /* Repeated stop requests are idempotent and retain the first reason. */
    assert(!modesLifecycleRequestShutdown(
        &lifecycle, MODES_SHUTDOWN_SIGTERM));
    modesLifecycleSnapshot(&lifecycle, &snapshot);
    assert(snapshot.reason == MODES_SHUTDOWN_SIGINT);
    assert(!snapshot.tx_accepting);
    assert(!modesLifecycleQueueTxTask(&lifecycle));
    assert(modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));
    assert(modesLifecycleClaimCleanup(&lifecycle));
    assert(!modesLifecycleClaimCleanup(&lifecycle));
    modesLifecycleDestroy(&lifecycle);

    /* Simulate normal concurrent RX/TX completion and one join each. */
    assert(modesLifecycleInit(&lifecycle) == 0);
    modesLifecycleSetThreadStarted(&lifecycle, MODES_THREAD_RX);
    modesLifecycleSetThreadStarted(&lifecycle, MODES_THREAD_TX);
    modesLifecycleSetThreadStatus(&lifecycle, MODES_THREAD_RX,
        MODES_THREAD_STOPPED);
    modesLifecycleSetThreadStatus(&lifecycle, MODES_THREAD_TX,
        MODES_THREAD_STOPPED);
    assert(modesLifecycleRequestShutdown(&lifecycle, MODES_SHUTDOWN_NORMAL));
    assert(modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_RX));
    assert(modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_RX));
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));
    modesLifecycleDestroy(&lifecycle);

    assert(modesShutdownReasonForSignal(SIGINT) == MODES_SHUTDOWN_SIGINT);
    assert(modesShutdownReasonForSignal(SIGTERM) == MODES_SHUTDOWN_SIGTERM);

    /* Thread-create, RX fatal, TX fatal, and partial-init reasons are
     * testable without creating UHD objects. */
    assert(modesLifecycleInit(&lifecycle) == 0);
    assert(modesLifecycleRequestShutdown(&lifecycle,
        MODES_SHUTDOWN_RX_THREAD_CREATE_ERROR));
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_RX));
    modesLifecycleDestroy(&lifecycle);

    assert(modesLifecycleInit(&lifecycle) == 0);
    assert(modesLifecycleRequestShutdown(&lifecycle,
        MODES_SHUTDOWN_TX_THREAD_CREATE_ERROR));
    assert(!modesLifecycleClaimJoin(&lifecycle, MODES_THREAD_TX));
    modesLifecycleDestroy(&lifecycle);

    assert(modesLifecycleInit(&lifecycle) == 0);
    assert(modesLifecycleRequestShutdown(
        &lifecycle, MODES_SHUTDOWN_RX_ERROR));
    modesLifecycleSnapshot(&lifecycle, &snapshot);
    assert(snapshot.reason == MODES_SHUTDOWN_RX_ERROR);
    modesLifecycleDestroy(&lifecycle);

    assert(modesLifecycleInit(&lifecycle) == 0);
    assert(modesLifecycleRequestShutdown(
        &lifecycle, MODES_SHUTDOWN_INIT_ERROR));
    assert(modesLifecycleClaimCleanup(&lifecycle));
    assert(!modesLifecycleClaimCleanup(&lifecycle));
    modesLifecycleDestroy(&lifecycle);
}

enum fakeSendMode {
    FAKE_SEND_ALL,
    FAKE_SEND_PARTIAL,
    FAKE_SEND_TIMEOUT
};

struct fakeTx {
    enum fakeSendMode send_mode;
    size_t max_samps;
    unsigned int send_calls;
    unsigned int sob_calls;
    unsigned int eob_calls;
    int stop_after_first_send;
    int stopping;
    int async_api_error;
    double now;
};

static int fakeMaxNumSamps(void *context, size_t *max_samps)
{
    struct fakeTx *fake = context;
    *max_samps = fake->max_samps;
    return 0;
}

static int fakeSend(void *context, const int16_t *samples, size_t count,
    enum txWorkerMetadataKind metadata, double timeout, size_t *sent)
{
    struct fakeTx *fake = context;
    (void)samples;
    (void)timeout;

    if (metadata == TX_WORKER_METADATA_EOB) {
        fake->eob_calls++;
        *sent = 0;
        return 0;
    }
    fake->send_calls++;
    if (metadata == TX_WORKER_METADATA_SOB) fake->sob_calls++;
    if (fake->send_mode == FAKE_SEND_TIMEOUT) {
        *sent = 0;
    } else if (fake->send_mode == FAKE_SEND_PARTIAL && count > 1) {
        *sent = count / 2;
    } else {
        *sent = count;
    }
    if (*sent > 0 && fake->stop_after_first_send) fake->stopping = 1;
    return 0;
}

static enum uhdTxAsyncReadResult fakeReadAsync(
    void *context, double timeout, struct uhdTxStats *stats)
{
    struct fakeTx *fake = context;
    fake->now += timeout;
    if (fake->async_api_error) {
        fake->async_api_error = 0;
        stats->async_errors++;
        return UHD_TX_ASYNC_API_ERROR;
    }
    return UHD_TX_ASYNC_NO_EVENT;
}

static int fakeStopping(void *context)
{
    return ((struct fakeTx *)context)->stopping;
}

static double fakeNow(void *context)
{
    return ((struct fakeTx *)context)->now;
}

static enum txWorkerResult runFakeBurst(
    struct fakeTx *fake, uint64_t count, struct uhdTxStats *stats)
{
    const struct txWorkerConfig config = {
        .requested_samples = count,
        .send_timeout = 1.0,
        .max_consecutive_timeouts = 3,
        .async_poll_timeout = 0.0,
        .async_drain_timeout = 0.05,
        .async_drain_seconds = 0.5
    };
    const struct txWorkerOps ops = {
        .context = fake,
        .max_num_samps = fakeMaxNumSamps,
        .send = fakeSend,
        .read_async = fakeReadAsync,
        .shutdown_requested = fakeStopping,
        .monotonic_seconds = fakeNow
    };

    memset(stats, 0, sizeof(*stats));
    return txWorkerRunFiniteBurst(&config, &ops, stats);
}

static void testTxWorkerScenarios(void)
{
    struct fakeTx fake = {.max_samps = 4};
    struct uhdTxStats stats;

    assert(runFakeBurst(&fake, 10, &stats) == TX_WORKER_OK);
    assert(stats.sent_samples == 10);
    assert(fake.sob_calls == 1);
    assert(fake.eob_calls == 1);
    assert(fake.now >= 0.5);          /* Missing ACK is bounded, not failure. */

    memset(&fake, 0, sizeof(fake));
    fake.max_samps = 8;
    fake.send_mode = FAKE_SEND_PARTIAL;
    assert(runFakeBurst(&fake, 8, &stats) == TX_WORKER_OK);
    assert(stats.partial_sends > 0);
    assert(stats.sent_samples == 8);
    assert(fake.eob_calls == 1);

    memset(&fake, 0, sizeof(fake));
    fake.max_samps = 8;
    fake.send_mode = FAKE_SEND_TIMEOUT;
    assert(runFakeBurst(&fake, 8, &stats) == TX_WORKER_ERROR);
    assert(stats.timeouts == 3);
    assert(fake.send_calls == 3);
    assert(fake.eob_calls == 0);      /* No accepted SOB, so no EOB. */

    memset(&fake, 0, sizeof(fake));
    fake.max_samps = 8;
    fake.async_api_error = 1;
    assert(runFakeBurst(&fake, 8, &stats) == TX_WORKER_ERROR);
    assert(stats.async_errors == 1);
    assert(fake.eob_calls == 1);      /* Started burst is still closed. */

    memset(&fake, 0, sizeof(fake));
    fake.max_samps = 4;
    fake.stop_after_first_send = 1;
    assert(runFakeBurst(&fake, 12, &stats) == TX_WORKER_STOPPED);
    assert(stats.sent_samples == 4);
    assert(fake.eob_calls == 1);
}

int main(void)
{
    testLifecycleScenarios();
    testTxWorkerScenarios();
    puts("Lifecycle and mocked TX worker tests passed");
    return 0;
}
