#define _POSIX_C_SOURCE 200809L

#include <errno.h>
#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

#include "tx_iq.h"

#define LOOPBACK_SKIP 77

static int writeAll(int fd, const void *data, size_t length)
{
    const uint8_t *bytes = data;

    while (length > 0) {
        ssize_t written = write(fd, bytes, length);
        if (written < 0 && errno == EINTR) continue;
        if (written <= 0) return -1;
        bytes += written;
        length -= (size_t)written;
    }
    return 0;
}

static char *runDump1090(const char *program, const char *iq_path,
    const char *mode, int *exit_status)
{
    int output_pipe[2];
    pid_t child;
    char *output = NULL;
    size_t used = 0;
    size_t capacity = 0;
    int status;

    if (pipe(output_pipe) != 0) return NULL;
    child = fork();
    if (child < 0) {
        close(output_pipe[0]);
        close(output_pipe[1]);
        return NULL;
    }
    if (child == 0) {
        int null_fd = open("/dev/null", O_WRONLY);
        close(output_pipe[0]);
        if (dup2(output_pipe[1], STDOUT_FILENO) < 0) _exit(126);
        close(output_pipe[1]);
        if (null_fd >= 0) {
            dup2(null_fd, STDERR_FILENO);
            close(null_fd);
        }
        if (strcmp(mode, "raw") == 0) {
            execl(program, program, "--ifile", iq_path,
                "--raw", "--no-fix", NULL);
        } else {
            execl(program, program, "--ifile", iq_path,
                "--stats", "--no-fix", NULL);
        }
        _exit(127);
    }

    close(output_pipe[1]);
    for (;;) {
        char chunk[512];
        ssize_t count = read(output_pipe[0], chunk, sizeof(chunk));
        char *resized;

        if (count < 0 && errno == EINTR) continue;
        if (count < 0) {
            free(output);
            output = NULL;
            break;
        }
        if (count == 0) break;
        if (used + (size_t)count + 1 > capacity) {
            size_t new_capacity = capacity == 0 ? 1024 : capacity * 2;
            while (new_capacity < used + (size_t)count + 1)
                new_capacity *= 2;
            resized = realloc(output, new_capacity);
            if (resized == NULL) {
                free(output);
                output = NULL;
                break;
            }
            output = resized;
            capacity = new_capacity;
        }
        memcpy(output + used, chunk, (size_t)count);
        used += (size_t)count;
    }
    close(output_pipe[0]);
    if (waitpid(child, &status, 0) != child) {
        free(output);
        return NULL;
    }
    *exit_status = WIFEXITED(status) ? WEXITSTATUS(status) : 128;
    if (output == NULL) return NULL;
    output[used] = '\0';
    return output;
}

static size_t countRawMessages(const char *output)
{
    size_t count = 0;
    const char *cursor = output;

    while (*cursor != '\0') {
        if ((cursor == output || cursor[-1] == '\n') && *cursor == '*')
            count++;
        cursor++;
    }
    return count;
}

static const char *findDefaultVector(void)
{
    static const char *candidates[] = {
        "Samples.iq8s",
        "../ADSB-Out-master/Samples.iq8s"
    };
    size_t j;

    for (j = 0; j < sizeof(candidates) / sizeof(candidates[0]); j++) {
        if (access(candidates[j], R_OK) == 0) return candidates[j];
    }
    return NULL;
}

int main(int argc, char **argv)
{
    const char *iq8s_path = argc > 1 ? argv[1] : findDefaultVector();
    const char *dump1090_path = argc > 2 ? argv[2] : "./dump1090";
    const char *message_even = "*8dabcdef5837703a064bb82e019e;";
    const char *message_odd = "*8dabcdef58377416effaf73ef33e;";
    struct txIqBuffer sc16;
    uint8_t *u8 = NULL;
    size_t u8_size = 0;
    char error[256];
    char temp_path[] = "/tmp/dump1090-loopback-XXXXXX";
    int temp_fd = -1;
    char *raw_output = NULL;
    char *stats_output = NULL;
    int child_status = 0;
    int result = 1;

    if (iq8s_path == NULL || access(iq8s_path, R_OK) != 0) {
        fprintf(stderr,
            "SKIP: Samples.iq8s was not found; software loopback was not "
            "claimed as passed.\n");
        return LOOPBACK_SKIP;
    }
    if (access(dump1090_path, X_OK) != 0) {
        fprintf(stderr, "dump1090 executable not found: %s\n", dump1090_path);
        return 1;
    }

    txIqBufferInit(&sc16);
    if (txIqLoadIq8sFile(iq8s_path, &sc16,
        error, sizeof(error)) != TX_IQ_OK) {
        fprintf(stderr, "Loading loopback vector failed: %s\n", error);
        goto cleanup;
    }
    if (txIqToDump1090U8(&sc16, &u8, &u8_size,
        error, sizeof(error)) != TX_IQ_OK) {
        fprintf(stderr, "Converting loopback vector failed: %s\n", error);
        goto cleanup;
    }
    if (u8_size != sc16.sample_count * 2) {
        fprintf(stderr, "Loopback sample count changed during conversion.\n");
        goto cleanup;
    }

    temp_fd = mkstemp(temp_path);
    if (temp_fd < 0) {
        fprintf(stderr, "Creating loopback u8 file failed: %s\n",
            strerror(errno));
        goto cleanup;
    }
    if (writeAll(temp_fd, u8, u8_size) != 0) {
        fprintf(stderr, "Writing loopback u8 file failed: %s\n",
            strerror(errno));
        close(temp_fd);
        temp_fd = -1;
        goto cleanup;
    }
    if (close(temp_fd) != 0) {
        fprintf(stderr, "Closing loopback u8 file failed: %s\n",
            strerror(errno));
        temp_fd = -1;
        goto cleanup;
    }
    temp_fd = -1;

    raw_output = runDump1090(dump1090_path, temp_path, "raw", &child_status);
    if (raw_output == NULL || child_status != 0 ||
        strstr(raw_output, message_even) == NULL ||
        strstr(raw_output, message_odd) == NULL ||
        countRawMessages(raw_output) != 2) {
        fprintf(stderr, "Loopback did not recover both expected messages.\n");
        goto cleanup;
    }

    stats_output = runDump1090(
        dump1090_path, temp_path, "stats", &child_status);
    if (stats_output == NULL || child_status != 0 ||
        strstr(stats_output, "2 with good crc") == NULL ||
        strstr(stats_output, "0 errors corrected") == NULL ||
        strstr(stats_output, "2 total usable messages") == NULL) {
        fprintf(stderr, "Loopback CRC/statistics verification failed.\n");
        goto cleanup;
    }

    printf("TX IQ software loopback passed: samples=%zu messages=2 "
        "good-crc=2 corrected=0\n", sc16.sample_count);
    result = 0;

cleanup:
    if (temp_fd >= 0) close(temp_fd);
    if (temp_path[0] != '\0') unlink(temp_path);
    free(raw_output);
    free(stats_output);
    free(u8);
    txIqBufferFree(&sc16);
    return result;
}
