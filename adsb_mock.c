#define _POSIX_C_SOURCE 200809L

#include "interactive_tx.h"
#include "rx_group.h"
#include "terminal_style.h"

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define MOCK_OUTPUT_SIZE 65536

struct mockTask {
    struct txIqBuffer iq;
    uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES];
    size_t frame_count;
    uint64_t id;
    int pending;
};

static int submitMock(void *context, struct txIqBuffer *iq, uint64_t id,
    const char *description, const char *iq_path,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count)
{
    struct mockTask *task = context;
    (void)description;
    (void)iq_path;
    if (task->pending || frame_count == 0) return 0;
    task->iq = *iq;
    txIqBufferInit(iq);
    memcpy(task->frames, frames, frame_count * ADSB_TX_FRAME_BYTES);
    task->frame_count = frame_count;
    task->id = id;
    task->pending = 1;
    return 1;
}

static int writeAll(int fd, const uint8_t *bytes, size_t count)
{
    while (count > 0) {
        ssize_t written = write(fd, bytes, count);
        if (written < 0 && errno == EINTR) continue;
        if (written <= 0) return 0;
        bytes += written;
        count -= (size_t)written;
    }
    return 1;
}

static int decodeIq(const char *iq_path, char output[MOCK_OUTPUT_SIZE])
{
    char path[] = "/tmp/dump1090-mock-output-XXXXXX";
    int fd = mkstemp(path);
    int status;
    pid_t waited;
    ssize_t count;
    pid_t child;

    if (fd < 0) return 0;
    unlink(path);
    child = fork();
    if (child == 0) {
        int quiet = open("/dev/null", O_WRONLY);
        if (dup2(fd, STDOUT_FILENO) < 0) _exit(127);
        if (quiet >= 0) {
            dup2(quiet, STDERR_FILENO);
            close(quiet);
        }
        close(fd);
        execl("./dump1090", "dump1090", "--ifile", iq_path,
            "--no-fix", NULL);
        _exit(127);
    }
    if (child < 0) {
        close(fd);
        return 0;
    }
    do {
        waited = waitpid(child, &status, 0);
    } while (waited < 0 && errno == EINTR);
    if (waited < 0) {
        close(fd);
        return 0;
    }
    if (lseek(fd, 0, SEEK_SET) < 0) {
        close(fd);
        return 0;
    }
    count = read(fd, output, MOCK_OUTPUT_SIZE - 1);
    close(fd);
    if (count < 0 || count == MOCK_OUTPUT_SIZE - 1) return 0;
    output[count] = '\0';
    return WIFEXITED(status) && WEXITSTATUS(status) == 0;
}

static int isFrameLine(const char *start)
{
    size_t j;
    if (start == NULL || start[0] != '*') return 0;
    if (strlen(start) < ADSB_TX_FRAME_BYTES * 2 + 2) return 0;
    for (j = 1; j <= ADSB_TX_FRAME_BYTES * 2; j++) {
        char c = start[j];
        if (!((c >= '0' && c <= '9') || (c >= 'A' && c <= 'F') ||
            (c >= 'a' && c <= 'f'))) return 0;
    }
    return start[ADSB_TX_FRAME_BYTES * 2 + 1] == ';';
}

static int blockHas(const char *block, size_t length, const char *needle)
{
    size_t width = strlen(needle);
    size_t j;

    if (width > length) return 0;
    for (j = 0; j + width <= length; j++)
        if (memcmp(block + j, needle, width) == 0) return 1;
    return 0;
}

/* Return the decoder's own detailed block for each expected frame. */
static void collectDecoded(const char *output, struct rxGroup *group,
    const char **blocks, size_t *lengths)
{
    const char *line = output;
    char expected[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES * 2 + 1];
    size_t j;

    for (j = 0; j < group->frame_count; j++)
        adsbTxFrameHex(group->frames[j], expected[j]);
    while (*line != '\0') {
        const char *next = strchr(line, '\n');
        const char *end;
        int match = -1;
        if (!next) next = line + strlen(line);
        if (isFrameLine(line)) {
            for (j = 0; j < group->frame_count; j++) {
                if (strncasecmp(line + 1, expected[j], ADSB_TX_FRAME_BYTES * 2) == 0) {
                    match = (int)j;
                    break;
                }
            }
            if (match >= 0) {
                end = next;
                while (*end != '\0') {
                    const char *following = strchr(end + 1, '\n');
                    const char *candidate = end + 1;
                    if (isFrameLine(candidate)) break;
                    if (!following) {
                        end = candidate + strlen(candidate);
                        break;
                    }
                    end = following;
                }
                if (blockHas(line, (size_t)(end - line),
                        "CRC: 000000 (ok)")) {
                    rxGroupObserve(group, group->frames[match]);
                    blocks[match] = line;
                    lengths[match] = (size_t)(end - line);
                }
            }
        }
        line = *next == '\0' ? next : next + 1;
    }
}

static int runMockTask(struct mockTask *task, unsigned int groups,
    unsigned int interval_ms, unsigned int drop_group)
{
    char iq_path[] = "/tmp/dump1090-mock-iq-XXXXXX";
    char output[MOCK_OUTPUT_SIZE];
    char error[256];
    uint8_t *u8 = NULL;
    size_t u8_size = 0;
    unsigned int number;
    int fd;

    if (txIqToDump1090U8(&task->iq, &u8, &u8_size,
            error, sizeof(error)) != TX_IQ_OK) {
        terminalPrint(stdout, TERM_RED, "[ERROR] mock IQ conversion: %s\n", error);
        return 0;
    }
    fd = mkstemp(iq_path);
    if (fd < 0) {
        terminalPrint(stdout, TERM_RED, "[ERROR] writing mock IQ: %s\n", strerror(errno));
        free(u8);
        return 0;
    }
    if (!writeAll(fd, u8, u8_size)) {
        terminalPrint(stdout, TERM_RED, "[ERROR] writing mock IQ: %s\n", strerror(errno));
        close(fd);
        unlink(iq_path);
        free(u8);
        return 0;
    }
    if (close(fd) != 0) {
        terminalPrint(stdout, TERM_RED, "[ERROR] closing mock IQ: %s\n", strerror(errno));
        unlink(iq_path);
        free(u8);
        return 0;
    }
    free(u8);

    for (number = 1; number <= groups; number++) {
        struct rxGroup group = {0};
        const char *blocks[ADSB_TX_MAX_FRAMES] = {0};
        size_t lengths[ADSB_TX_MAX_FRAMES] = {0};
        size_t j;
        int complete = 1;
        int decoded = 0;

        rxGroupStart(&group, number, task->frames, task->frame_count);
        terminalPrint(stdout, TERM_YELLOW,
            "\n----- TX task #%llu, group %u/%u -----\n"
            "[TX mock IQ] samples=%zu frames=%zu (software only)\n",
            (unsigned long long)task->id, number, groups,
            task->iq.sample_count, task->frame_count);
        if (number != drop_group) {
            decoded = decodeIq(iq_path, output);
            if (decoded) collectDecoded(output, &group, blocks, lengths);
            else terminalPrint(stdout, TERM_RED,
                "[ERROR] software decoder failed for group %u\n", number);
        }
        for (j = 0; j < group.frame_count; j++)
            if (group.received[j] == 0) complete = 0;
        if (complete && group.frame_count == 2 &&
            (!blocks[1] || !blockHas(blocks[1], lengths[1], "Latitude :") ||
             !blockHas(blocks[1], lengths[1], "Longitude:")))
            complete = 0;
        if (complete) {
            terminalPrint(stdout, TERM_RED_BOLD,
                "----- RX group %u/%u -----\n[RX valid ADS-B]\n",
                number, groups);
            for (j = 0; j < group.frame_count; j++) {
                char hex[ADSB_TX_FRAME_BYTES * 2 + 1];
                adsbTxFrameHex(group.frames[j], hex);
                terminalPrint(stdout, TERM_WHITE, "  %s HEX: *%s;\n",
                    group.frame_count == 2 ? (j == 0 ? "Even" : "Odd") : "Frame",
                    hex);
            }
            /* The odd block contains the resolved position after both CPR frames. */
            j = group.frame_count - 1;
            terminalPrint(stdout, TERM_WHITE, "%.*s\n",
                (int)lengths[j], blocks[j]);
        } else {
            terminalPrint(stdout, TERM_RED,
                "----- RX group %u/%u -----\n[RX no matching ADS-B] "
                "received=%llu/%zu frames\n", number, groups,
                (unsigned long long)(group.received[0] + group.received[1]),
                group.frame_count);
        }
        fflush(stdout);
        if (number < groups) {
            struct timespec wait_time = {
                .tv_sec = interval_ms / 1000,
                .tv_nsec = (long)(interval_ms % 1000) * 1000000L
            };
            while (nanosleep(&wait_time, &wait_time) < 0 && errno == EINTR) {}
        }
    }
    unlink(iq_path);
    return 1;
}

static int parsePositive(const char *text, unsigned int *value)
{
    char *end;
    unsigned long parsed;
    errno = 0;
    parsed = strtoul(text, &end, 10);
    if (errno || end == text || *end != '\0' || parsed == 0 || parsed > 10000)
        return 0;
    *value = (unsigned int)parsed;
    return 1;
}

int main(int argc, char **argv)
{
    struct interactiveTxSession session;
    struct mockTask task = {0};
    unsigned int groups = 100, interval_ms = 1000, drop_group = 0;
    const char *iq_dir = "tx_iq";
    char error[256];
    int j;

    for (j = 1; j < argc; j++) {
        if (!strcmp(argv[j], "--groups") && j + 1 < argc) {
            if (!parsePositive(argv[++j], &groups)) goto usage;
        } else if (!strcmp(argv[j], "--interval-ms") && j + 1 < argc) {
            if (!parsePositive(argv[++j], &interval_ms)) goto usage;
        } else if (!strcmp(argv[j], "--drop-group") && j + 1 < argc) {
            if (!parsePositive(argv[++j], &drop_group)) goto usage;
        } else if (!strcmp(argv[j], "--tx-iq-dir") && j + 1 < argc) {
            iq_dir = argv[++j];
        } else if (!strcmp(argv[j], "--help")) {
            printf("Usage: %s [--groups 100] [--interval-ms 1000] "
                   "[--tx-iq-dir DIR] [--drop-group N]\n", argv[0]);
            return 0;
        } else goto usage;
    }
    if (drop_group > groups) goto usage;
    if (!interactiveTxInit(&session, iq_dir, 1, 1, error, sizeof(error))) {
        terminalPrint(stderr, TERM_RED, "[ERROR] mock setup: %s\n", error);
        return 1;
    }
    terminalPrint(stdout, TERM_CYAN,
        "----- ADS-B software loopback -----\n"
        "Mock groups=%u interval=%u ms; no RF transmission.\n",
        groups, interval_ms);
    session.started = 1;
    terminalPrint(stdout, TERM_GREEN,
        "\n----- Input -----\nEnter 'help' for formats or 'quit' to stop.\n");
    interactiveTxRedisplayPrompt(&session);
    for (;;) {
        enum interactiveTxInputResult result =
            interactiveTxPoll(&session, submitMock, &task);
        if (result == INTERACTIVE_TX_STOP_REQUESTED) break;
        if (result == INTERACTIVE_TX_INPUT_ERROR) return 1;
        if (task.pending) {
            int ok = runMockTask(&task, groups, interval_ms, drop_group);
            txIqBufferFree(&task.iq);
            task.pending = 0;
            interactiveTxFinishTask(&session);
            if (!ok) return 1;
        } else if (result == INTERACTIVE_TX_NO_INPUT) {
            struct timespec wait_time = {.tv_sec = 0, .tv_nsec = 50000000L};
            nanosleep(&wait_time, NULL);
        }
    }
    return 0;
usage:
    fprintf(stderr, "[ERROR] invalid mock option; use --help\n");
    return 2;
}
