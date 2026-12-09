#include "interactive_tx.h"
#include "terminal_style.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <poll.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

static void setError(char *error, size_t error_size, const char *message)
{
    if (error != NULL && error_size > 0)
        snprintf(error, error_size, "%s", message);
}

static void updatePrompt(struct interactiveTxSession *session)
{
    const char *text = "";

    switch (session->state) {
    case INTERACTIVE_TX_ICAO:
        text = "ICAO (6 hex digits; help/quit): ";
        break;
    case INTERACTIVE_TX_TYPE:
        text = "type (1=position, 2=identification, 3=raw DF17): ";
        break;
    case INTERACTIVE_TX_POSITION_LATITUDE:
        text = "latitude [-90..90]: ";
        break;
    case INTERACTIVE_TX_POSITION_LONGITUDE:
        text = "longitude [-180..180]: ";
        break;
    case INTERACTIVE_TX_POSITION_ALTITUDE:
        text = "barometric altitude ft [-1000..50175, step 25]: ";
        break;
    case INTERACTIVE_TX_IDENT_CALLSIGN:
        text = "callsign [1..8, A-Z/0-9/space]: ";
        break;
    case INTERACTIVE_TX_IDENT_CATEGORY:
        text = "emitter category [0..7]: ";
        break;
    case INTERACTIVE_TX_RAW_FRAME:
        text = "DF17 frame [28 hex digits with valid CRC]: ";
        break;
    }
    snprintf(session->prompt, sizeof(session->prompt), "adsb-tx> %s", text);
}

static void resetRequest(struct interactiveTxSession *session)
{
    memset(&session->request, 0, sizeof(session->request));
    session->state = INTERACTIVE_TX_ICAO;
    updatePrompt(session);
}

static char *trim(char *text)
{
    char *end;

    while (isspace((unsigned char)*text)) text++;
    end = text + strlen(text);
    while (end > text && isspace((unsigned char)end[-1])) end--;
    *end = '\0';
    return text;
}

static int equalIgnoreCase(const char *left, const char *right)
{
    while (*left != '\0' && *right != '\0') {
        if (tolower((unsigned char)*left) !=
            tolower((unsigned char)*right)) return 0;
        left++;
        right++;
    }
    return *left == '\0' && *right == '\0';
}

static int parseDouble(const char *text, double *value)
{
    char *end;

    errno = 0;
    *value = strtod(text, &end);
    while (isspace((unsigned char)*end)) end++;
    return errno == 0 && end != text && *end == '\0' && isfinite(*value);
}

static int parseLong(const char *text, long *value)
{
    char *end;

    errno = 0;
    *value = strtol(text, &end, 10);
    while (isspace((unsigned char)*end)) end++;
    return errno == 0 && end != text && *end == '\0';
}

int interactiveTxInit(struct interactiveTxSession *session,
    const char *output_dir, unsigned int interpolation, unsigned int repeat,
    char *error, size_t error_size)
{
    struct stat info;
    size_t length;

    if (session == NULL || output_dir == NULL || output_dir[0] == '\0' ||
        interpolation == 0 || repeat == 0) {
        setError(error, error_size, "invalid interactive TX configuration");
        return 0;
    }
    length = strlen(output_dir);
    if (length >= sizeof(session->output_dir)) {
        setError(error, error_size, "interactive TX output directory is too long");
        return 0;
    }
    if (stat(output_dir, &info) != 0) {
        if (errno != ENOENT || mkdir(output_dir, 0775) != 0) {
            if (error != NULL && error_size > 0)
                snprintf(error, error_size,
                    "creating IQ output directory '%s': %s",
                    output_dir, strerror(errno));
            return 0;
        }
    } else if (!S_ISDIR(info.st_mode)) {
        setError(error, error_size,
            "interactive TX IQ output path is not a directory");
        return 0;
    }

    memset(session, 0, sizeof(*session));
    snprintf(session->output_dir, sizeof(session->output_dir), "%s",
        output_dir);
    session->interpolation = interpolation;
    session->repeat = repeat;
    session->next_id = 1;
    resetRequest(session);
    if (error != NULL && error_size > 0) error[0] = '\0';
    return 1;
}

void interactiveTxStart(struct interactiveTxSession *session)
{
    if (session == NULL) return;
    session->started = 1;
    terminalPrint(stdout, TERM_GREEN,
        "\n----- Input -----\nADS-B interactive TX ready. RX remains active while you enter "
        "messages.\n");
    terminalPrint(stdout, TERM_GREEN, "Enter 'help' for formats, 'quit' for orderly shutdown, "
        "or press Ctrl+C.\n");
    if (session->continuous_test)
        terminalPrint(stdout, TERM_GREEN,
            "During a timed TX test, enter 'stop' to end the test and return to the ICAO prompt.\n");
    interactiveTxRedisplayPrompt(session);
}

void interactiveTxSetContinuousTest(struct interactiveTxSession *session, int enabled)
{
    if (session != NULL) session->continuous_test = enabled != 0;
}

void interactiveTxRedisplayPrompt(const struct interactiveTxSession *session)
{
    if (session == NULL || !session->started) return;
    terminalPrint(stdout, TERM_GREEN, "%s", session->prompt);
    fflush(stdout);
}

void interactiveTxFinishTask(struct interactiveTxSession *session)
{
    if (session == NULL || !session->awaiting_result) return;
    session->awaiting_result = 0;
    terminalPrint(stdout, TERM_GREEN, "----- Input -----\n");
    interactiveTxRedisplayPrompt(session);
}

static void printHelp(void)
{
    terminalPrint(stdout, TERM_GREEN, "\n----- Input formats -----\nMessage types:\n");
    terminalPrint(stdout, TERM_GREEN, "  1 position       ICAO + latitude + longitude + altitude; "
        "generates even/odd DF17 frames\n");
    terminalPrint(stdout, TERM_GREEN, "  2 identification ICAO + callsign + emitter category; "
        "generates one DF17 frame\n");
    terminalPrint(stdout, TERM_GREEN, "  3 raw DF17       ICAO + complete 28-hex-digit DF17 frame "
        "with valid CRC\n");
}

static enum interactiveTxInputResult finishRequest(
    struct interactiveTxSession *session, interactiveTxSubmitFn submit,
    void *context)
{
    struct adsbTxResult result;
    char error[256];
    char path[INTERACTIVE_TX_PATH_SIZE];
    char description[128];
    uint64_t id = session->next_id++;
    size_t j;
    int accepted;

    adsbTxResultInit(&result);
    if (!adsbTxBuild(&session->request, session->interpolation,
        session->repeat, &result, error, sizeof(error))) {
        terminalPrint(stdout, TERM_RED, "[TX input error] %s\n", error);
        adsbTxResultFree(&result);
        resetRequest(session);
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    if (snprintf(path, sizeof(path), "%s/%06llu_%06X_%s.iq8s",
        session->output_dir, (unsigned long long)id, session->request.icao,
        adsbTxTypeName(session->request.type)) >= (int)sizeof(path)) {
        terminalPrint(stdout, TERM_RED, "[TX error] IQ output path is too long\n");
        adsbTxResultFree(&result);
        resetRequest(session);
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    if (!adsbTxWriteIq8s(&result, path, error, sizeof(error))) {
        terminalPrint(stdout, TERM_RED, "[TX error] %s\n", error);
        adsbTxResultFree(&result);
        resetRequest(session);
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }

    terminalPrint(stdout, TERM_YELLOW, "\n----- TX -----\n[TX generated #%llu] type=%s ICAO=%06X\n",
        (unsigned long long)id, adsbTxTypeName(session->request.type),
        session->request.icao);
    for (j = 0; j < result.frame_count; j++) {
        char hex[ADSB_TX_FRAME_BYTES * 2 + 1];
        adsbTxFrameHex(result.frames[j], hex);
        terminalPrint(stdout, TERM_YELLOW, "  frame[%zu]=*%s;\n", j, hex);
    }
    terminalPrint(stdout, TERM_YELLOW, "  IQ=%s samples=%zu interpolation=%u repeat=%u\n",
        path, result.iq.sample_count, result.interpolation, result.repeat);

    snprintf(description, sizeof(description), "%s ICAO=%06X frames=%zu",
        adsbTxTypeName(session->request.type), session->request.icao,
        result.frame_count);
    accepted = submit != NULL && submit(context, &result.iq, id,
        description, path, result.frames, result.frame_count);
    if (accepted)
        terminalPrint(stdout, TERM_YELLOW, "  queued=yes\n");
    else
        terminalPrint(stdout, TERM_RED, "[TX error] queued=no (TX queue stopped or full; IQ file retained)\n");
    adsbTxResultFree(&result);
    resetRequest(session);
    session->awaiting_result = accepted && session->started;
    if (!session->awaiting_result) interactiveTxRedisplayPrompt(session);
    return INTERACTIVE_TX_INPUT_HANDLED;
}

enum interactiveTxInputResult interactiveTxHandleLine(
    struct interactiveTxSession *session, const char *line,
    interactiveTxSubmitFn submit, void *context)
{
    char copy[512];
    char error[256];
    char *value;
    long integer;

    if (session == NULL || line == NULL) return INTERACTIVE_TX_INPUT_ERROR;
    if (strlen(line) >= sizeof(copy)) {
        terminalPrint(stdout, TERM_RED, "[TX input error] line is too long\n");
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    snprintf(copy, sizeof(copy), "%s", line);
    value = trim(copy);
    if (value[0] == '\0') {
        if (!session->awaiting_result) interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    if (equalIgnoreCase(value, "quit") || equalIgnoreCase(value, "exit") ||
        equalIgnoreCase(value, "q")) {
        terminalPrint(stdout, TERM_GRAY, "\nADS-B interactive TX shutdown requested.\n");
        return INTERACTIVE_TX_STOP_REQUESTED;
    }
    if (session->awaiting_result && session->continuous_test) {
        if (equalIgnoreCase(value, "stop"))
            return INTERACTIVE_TX_TEST_STOP_REQUESTED;
        terminalPrint(stdout, TERM_GREEN,
            "[TX test] Running; enter 'stop' to end this test or 'quit' to exit.\n");
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    if (equalIgnoreCase(value, "help") || !strcmp(value, "?")) {
        printHelp();
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }

    switch (session->state) {
    case INTERACTIVE_TX_ICAO:
        if (!adsbTxParseIcao(value, &session->request.icao,
            error, sizeof(error))) {
            terminalPrint(stdout, TERM_RED, "[TX input error] %s\n", error);
            break;
        }
        session->state = INTERACTIVE_TX_TYPE;
        break;
    case INTERACTIVE_TX_TYPE:
        if (!strcmp(value, "1") || equalIgnoreCase(value, "position")) {
            session->request.type = ADSB_TX_AIRBORNE_POSITION;
            session->state = INTERACTIVE_TX_POSITION_LATITUDE;
        } else if (!strcmp(value, "2") ||
            equalIgnoreCase(value, "identification") ||
            equalIgnoreCase(value, "ident")) {
            session->request.type = ADSB_TX_IDENTIFICATION;
            session->state = INTERACTIVE_TX_IDENT_CALLSIGN;
        } else if (!strcmp(value, "3") ||
            equalIgnoreCase(value, "raw")) {
            session->request.type = ADSB_TX_RAW_DF17;
            session->state = INTERACTIVE_TX_RAW_FRAME;
        } else {
            terminalPrint(stdout, TERM_RED, "[TX input error] choose 1, 2, or 3\n");
        }
        break;
    case INTERACTIVE_TX_POSITION_LATITUDE:
        if (!parseDouble(value, &session->request.data.position.latitude) ||
            session->request.data.position.latitude < -90.0 ||
            session->request.data.position.latitude > 90.0) {
            terminalPrint(stdout, TERM_RED, "[TX input error] latitude must be -90..90\n");
            break;
        }
        session->state = INTERACTIVE_TX_POSITION_LONGITUDE;
        break;
    case INTERACTIVE_TX_POSITION_LONGITUDE:
        if (!parseDouble(value, &session->request.data.position.longitude) ||
            session->request.data.position.longitude < -180.0 ||
            session->request.data.position.longitude > 180.0) {
            terminalPrint(stdout, TERM_RED, "[TX input error] longitude must be -180..180\n");
            break;
        }
        session->state = INTERACTIVE_TX_POSITION_ALTITUDE;
        break;
    case INTERACTIVE_TX_POSITION_ALTITUDE:
        if (!parseLong(value, &integer) || integer < -1000 ||
            integer > 50175 || (integer + 1000) % 25 != 0) {
            terminalPrint(stdout, TERM_RED, "[TX input error] altitude must be -1000..50175 "
                "in 25-foot steps\n");
            break;
        }
        session->request.data.position.altitude_ft = (int)integer;
        return finishRequest(session, submit, context);
    case INTERACTIVE_TX_IDENT_CALLSIGN: {
        size_t j;
        size_t length = strlen(value);
        if (length == 0 || length > 8) {
            terminalPrint(stdout, TERM_RED, "[TX input error] callsign must contain 1..8 characters\n");
            break;
        }
        for (j = 0; j < length; j++) {
            int ch = toupper((unsigned char)value[j]);
            if (!((ch >= 'A' && ch <= 'Z') ||
                (ch >= '0' && ch <= '9') || ch == ' ' || ch == '_')) {
                terminalPrint(stdout, TERM_RED, "[TX input error] callsign supports A-Z, 0-9, "
                    "space, underscore\n");
                interactiveTxRedisplayPrompt(session);
                return INTERACTIVE_TX_INPUT_HANDLED;
            }
            session->request.data.identification.callsign[j] = (char)ch;
        }
        session->request.data.identification.callsign[length] = '\0';
        session->state = INTERACTIVE_TX_IDENT_CATEGORY;
        break;
    }
    case INTERACTIVE_TX_IDENT_CATEGORY:
        if (!parseLong(value, &integer) || integer < 0 || integer > 7) {
            terminalPrint(stdout, TERM_RED, "[TX input error] emitter category must be 0..7\n");
            break;
        }
        session->request.data.identification.category =
            (unsigned int)integer;
        return finishRequest(session, submit, context);
    case INTERACTIVE_TX_RAW_FRAME:
        if (!adsbTxParseRawFrame(value, session->request.icao,
            session->request.data.raw.frame, error, sizeof(error))) {
            terminalPrint(stdout, TERM_RED, "[TX input error] %s\n", error);
            break;
        }
        return finishRequest(session, submit, context);
    }

    updatePrompt(session);
    interactiveTxRedisplayPrompt(session);
    return INTERACTIVE_TX_INPUT_HANDLED;
}

enum interactiveTxInputResult interactiveTxPoll(
    struct interactiveTxSession *session, interactiveTxSubmitFn submit,
    void *context)
{
    struct pollfd descriptor = {
        .fd = STDIN_FILENO,
        .events = POLLIN | POLLHUP
    };
    char line[512];
    int ready;

    if (session == NULL || !session->started ||
        (session->awaiting_result && !session->continuous_test))
        return INTERACTIVE_TX_NO_INPUT;
    if (session->input_closed)
        return session->awaiting_result ? INTERACTIVE_TX_NO_INPUT :
            INTERACTIVE_TX_STOP_REQUESTED;
    ready = poll(&descriptor, 1, 0);
    if (ready < 0) {
        if (errno == EINTR) return INTERACTIVE_TX_NO_INPUT;
        terminalPrint(stdout, TERM_RED, "[TX input error] polling stdin: %s\n", strerror(errno));
        return INTERACTIVE_TX_INPUT_ERROR;
    }
    if (ready == 0) return INTERACTIVE_TX_NO_INPUT;
    if (fgets(line, sizeof(line), stdin) == NULL) {
        if (feof(stdin)) {
            if (session->awaiting_result && session->continuous_test) {
                session->input_closed = 1;
                terminalPrint(stdout, TERM_GRAY,
                    "\nADS-B test input closed; finishing the timed test.\n");
                return INTERACTIVE_TX_NO_INPUT;
            }
            terminalPrint(stdout, TERM_GRAY, "\nADS-B interactive TX input closed.\n");
            return INTERACTIVE_TX_STOP_REQUESTED;
        }
        clearerr(stdin);
        terminalPrint(stdout, TERM_RED, "[TX input error] reading stdin: %s\n", strerror(errno));
        return INTERACTIVE_TX_INPUT_ERROR;
    }
    if (strchr(line, '\n') == NULL && !feof(stdin)) {
        int ch;
        while ((ch = fgetc(stdin)) != '\n' && ch != EOF) {}
        terminalPrint(stdout, TERM_RED, "[TX input error] line is too long\n");
        interactiveTxRedisplayPrompt(session);
        return INTERACTIVE_TX_INPUT_HANDLED;
    }
    return interactiveTxHandleLine(session, line, submit, context);
}
