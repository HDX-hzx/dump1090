#define _POSIX_C_SOURCE 200809L

#include "interactive_tx.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

struct capture {
    int count;
    uint64_t last_id;
    size_t last_samples;
    struct txIqBuffer iq;
    char path[512];
};

static int captureSubmit(void *context, struct txIqBuffer *iq, uint64_t id,
    const char *description, const char *iq_path,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count)
{
    struct capture *capture = context;
    (void)description;
    (void)frames;
    assert(frame_count > 0);
    capture->count++;
    capture->last_id = id;
    capture->last_samples = iq->sample_count;
    capture->iq = *iq;
    txIqBufferInit(iq);
    snprintf(capture->path, sizeof(capture->path), "%s", iq_path);
    return 1;
}

int main(void)
{
    char directory[] = "/tmp/dump1090-interactive-tx-XXXXXX";
    struct interactiveTxSession session;
    struct capture capture;
    char error[256];

    assert(mkdtemp(directory) != NULL);
    memset(&capture, 0, sizeof(capture));
    txIqBufferInit(&capture.iq);
    assert(interactiveTxInit(
        &session, directory, 2, 3, error, sizeof(error)));

    assert(interactiveTxHandleLine(
        &session, "ABCDEF", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "position", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "12.34", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "56.78", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "10000", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(capture.count == 1);
    assert(capture.last_id == 1);
    assert(capture.last_samples == 2048 * 2 * 3);
    assert(access(capture.path, R_OK) == 0);
    txIqBufferFree(&capture.iq);
    assert(unlink(capture.path) == 0);

    assert(interactiveTxHandleLine(
        &session, "4B9696", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "2", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "TEST123", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "1", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(capture.count == 2);
    assert(capture.last_id == 2);
    assert(capture.last_samples == 1008 * 2 * 3);
    txIqBufferFree(&capture.iq);
    assert(unlink(capture.path) == 0);

    /* A live console waits for the matching RX group before prompting again. */
    interactiveTxStart(&session);
    assert(interactiveTxHandleLine(
        &session, "123ABC", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "2", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "TEST123", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "1", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(capture.last_id == 3);
    assert(session.awaiting_result);
    assert(session.state == INTERACTIVE_TX_ICAO);
    assert(interactiveTxPoll(&session, captureSubmit, &capture) ==
        INTERACTIVE_TX_NO_INPUT);
    interactiveTxFinishTask(&session);
    assert(!session.awaiting_result);
    txIqBufferFree(&capture.iq);
    assert(unlink(capture.path) == 0);

    interactiveTxSetContinuousTest(&session, 1);
    assert(interactiveTxHandleLine(
        &session, "123ABC", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "2", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "TEST123", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(interactiveTxHandleLine(
        &session, "1", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(session.awaiting_result);
    assert(interactiveTxHandleLine(
        &session, "another message", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(session.state == INTERACTIVE_TX_ICAO);
    {
        int saved_stdin = dup(STDIN_FILENO);
        int input_pipe[2];
        assert(saved_stdin >= 0);
        assert(pipe(input_pipe) == 0);
        assert(write(input_pipe[1], "stop\n", 5) == 5);
        assert(close(input_pipe[1]) == 0);
        assert(dup2(input_pipe[0], STDIN_FILENO) == STDIN_FILENO);
        assert(close(input_pipe[0]) == 0);
        assert(interactiveTxPoll(&session, captureSubmit, &capture) ==
            INTERACTIVE_TX_TEST_STOP_REQUESTED);
        assert(dup2(saved_stdin, STDIN_FILENO) == STDIN_FILENO);
        assert(close(saved_stdin) == 0);
        clearerr(stdin);
    }
    assert(session.awaiting_result);
    interactiveTxFinishTask(&session);
    assert(!session.awaiting_result);
    assert(interactiveTxHandleLine(
        &session, "ABCDEF", captureSubmit, &capture) ==
        INTERACTIVE_TX_INPUT_HANDLED);
    assert(session.state == INTERACTIVE_TX_TYPE);
    txIqBufferFree(&capture.iq);
    assert(unlink(capture.path) == 0);

    assert(interactiveTxHandleLine(
        &session, "quit", captureSubmit, &capture) ==
        INTERACTIVE_TX_STOP_REQUESTED);
    assert(rmdir(directory) == 0);
    puts("Interactive ADS-B prompt and submission tests passed");
    return 0;
}
