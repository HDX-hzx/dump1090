#ifndef DUMP1090_INTERACTIVE_TX_H
#define DUMP1090_INTERACTIVE_TX_H

#include <stddef.h>
#include <stdint.h>

#include "adsb_tx.h"

#define INTERACTIVE_TX_PATH_SIZE 512
#define INTERACTIVE_TX_PROMPT_SIZE 160

enum interactiveTxState {
    INTERACTIVE_TX_ICAO = 0,
    INTERACTIVE_TX_TYPE,
    INTERACTIVE_TX_POSITION_LATITUDE,
    INTERACTIVE_TX_POSITION_LONGITUDE,
    INTERACTIVE_TX_POSITION_ALTITUDE,
    INTERACTIVE_TX_IDENT_CALLSIGN,
    INTERACTIVE_TX_IDENT_CATEGORY,
    INTERACTIVE_TX_RAW_FRAME
};

enum interactiveTxInputResult {
    INTERACTIVE_TX_NO_INPUT = 0,
    INTERACTIVE_TX_INPUT_HANDLED = 1,
    INTERACTIVE_TX_STOP_REQUESTED = 2,
    INTERACTIVE_TX_TEST_STOP_REQUESTED = 3,
    INTERACTIVE_TX_INPUT_ERROR = -1
};

typedef int (*interactiveTxSubmitFn)(void *context,
    struct txIqBuffer *iq, uint64_t id, const char *description,
    const char *iq_path,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count);

struct interactiveTxSession {
    enum interactiveTxState state;
    struct adsbTxRequest request;
    uint64_t next_id;
    unsigned int interpolation;
    unsigned int repeat;
    char output_dir[INTERACTIVE_TX_PATH_SIZE];
    char prompt[INTERACTIVE_TX_PROMPT_SIZE];
    int started;
    int awaiting_result;
    int continuous_test;
    int input_closed;
};

int interactiveTxInit(struct interactiveTxSession *session,
    const char *output_dir, unsigned int interpolation, unsigned int repeat,
    char *error, size_t error_size);
void interactiveTxStart(struct interactiveTxSession *session);
void interactiveTxRedisplayPrompt(const struct interactiveTxSession *session);
void interactiveTxFinishTask(struct interactiveTxSession *session);
void interactiveTxSetContinuousTest(struct interactiveTxSession *session, int enabled);

enum interactiveTxInputResult interactiveTxPoll(
    struct interactiveTxSession *session, interactiveTxSubmitFn submit,
    void *context);
enum interactiveTxInputResult interactiveTxHandleLine(
    struct interactiveTxSession *session, const char *line,
    interactiveTxSubmitFn submit, void *context);

#endif
