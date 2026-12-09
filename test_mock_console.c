#define _POSIX_C_SOURCE 200809L

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

static double nowSeconds(void)
{
    struct timespec now;
    assert(clock_gettime(CLOCK_MONOTONIC, &now) == 0);
    return now.tv_sec + now.tv_nsec / 1000000000.0;
}

static int occurrences(const char *text, const char *needle)
{
    int count = 0;
    size_t length = strlen(needle);
    while ((text = strstr(text, needle)) != NULL) {
        count++;
        text += length;
    }
    return count;
}

int main(void)
{
    static const char input[] = "ABCDEF\n1\n12.34\n56.78\n10000\nquit\n";
    char input_path[] = "/tmp/dump1090-mock-test-in-XXXXXX";
    char output_path[] = "/tmp/dump1090-mock-test-out-XXXXXX";
    char output[65536];
    int in_fd = mkstemp(input_path);
    int out_fd = mkstemp(output_path);
    int status;
    ssize_t count;
    pid_t child;
    double started, elapsed;

    assert(in_fd >= 0 && out_fd >= 0);
    assert(write(in_fd, input, sizeof(input) - 1) == (ssize_t)sizeof(input) - 1);
    assert(lseek(in_fd, 0, SEEK_SET) == 0);
    started = nowSeconds();
    child = fork();
    assert(child >= 0);
    if (child == 0) {
        assert(dup2(in_fd, STDIN_FILENO) >= 0);
        assert(dup2(out_fd, STDOUT_FILENO) >= 0);
        close(in_fd);
        close(out_fd);
        execl("./adsb_mock", "adsb_mock", "--groups", "3",
            "--interval-ms", "1000", "--drop-group", "2",
            "--tx-iq-dir", "/tmp/dump1090-mock-test-iq", NULL);
        _exit(127);
    }
    assert(waitpid(child, &status, 0) == child);
    elapsed = nowSeconds() - started;
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    assert(elapsed >= 1.9);
    assert(lseek(out_fd, 0, SEEK_SET) == 0);
    count = read(out_fd, output, sizeof(output) - 1);
    assert(count > 0 && count < (ssize_t)sizeof(output) - 1);
    output[count] = '\0';
    assert(occurrences(output, "[TX mock IQ]") == 3);
    assert(occurrences(output, "[RX valid ADS-B]") == 2);
    assert(occurrences(output, "[RX no matching ADS-B]") == 1);
    assert(occurrences(output, "Even HEX:") == 2);
    assert(occurrences(output, "Odd HEX:") == 2);
    assert(occurrences(output, "Latitude : 12.34002 deg") == 2);
    assert(occurrences(output, "adsb-tx> ICAO") == 2);
    assert(strstr(output, "RX summary:") == NULL);
    close(in_fd);
    close(out_fd);
    unlink(input_path);
    unlink(output_path);
    printf("Mock task console: 3 groups, 2 decoded, 1 missed, %.2f s\n",
        elapsed);
    return 0;
}
