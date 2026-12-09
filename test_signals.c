#include <assert.h>
#include <signal.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

static void expectCleanSignalExit(int signal_number, const char *iq_path)
{
    pid_t child = fork();
    int status = 0;
    int attempts;

    assert(child >= 0);
    if (child == 0) {
        if (iq_path != NULL) {
            execl("./dump1090", "dump1090", "--net-only",
                "--net-ro-port", "0", "--net-ri-port", "0",
                "--net-http-port", "0", "--net-sbs-port", "0",
                "--tx-iq-file", iq_path, NULL);
        } else {
            execl("./dump1090", "dump1090", "--net-only",
                "--net-ro-port", "0", "--net-ri-port", "0",
                "--net-http-port", "0", "--net-sbs-port", "0", NULL);
        }
        _exit(127);
    }

    usleep(200000);
    assert(kill(child, signal_number) == 0);
    for (attempts = 0; attempts < 50; attempts++) {
        pid_t result = waitpid(child, &status, WNOHANG);
        if (result == child) {
            assert(WIFEXITED(status));
            assert(WEXITSTATUS(status) == 0);
            return;
        }
        assert(result == 0);
        usleep(100000);
    }

    kill(child, SIGKILL);
    waitpid(child, &status, 0);
    assert(!"signal shutdown timed out");
}

int main(void)
{
    const int8_t iq8s[] = {0, 0};
    char path[] = "/tmp/dump1090-signal-iq-XXXXXX";
    int fd = mkstemp(path);

    assert(fd >= 0);
    assert(write(fd, iq8s, sizeof(iq8s)) == (ssize_t)sizeof(iq8s));
    assert(close(fd) == 0);
    expectCleanSignalExit(SIGINT, NULL);
    expectCleanSignalExit(SIGTERM, NULL);
    expectCleanSignalExit(SIGINT, path);
    expectCleanSignalExit(SIGTERM, path);
    assert(unlink(path) == 0);
    puts("SIGINT/SIGTERM and FILE_IQ no-auto-start tests passed");
    return 0;
}
