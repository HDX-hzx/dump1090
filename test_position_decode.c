#define _POSIX_C_SOURCE 200809L

#include "adsb_tx.h"
#include "rx_iq.h"

#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/types.h>
#include <sys/wait.h>
#include <unistd.h>

static void checkPosition(double expected_latitude, double expected_longitude,
    unsigned int interpolation, unsigned int repeat,
    int16_t receiver_peak, unsigned int rx_scale, int expect_decoded)
{
    struct adsbTxRequest request = {0};
    struct adsbTxResult result;
    uint8_t *u8 = NULL;
    size_t u8_size = 0;
    char error[256];
    char iq_path[] = "/tmp/dump1090-position-iq-XXXXXX";
    char output_path[] = "/tmp/dump1090-position-output-XXXXXX";
    char output[8192];
    int iq_fd, output_fd, status;
    ssize_t count;
    pid_t child;
    double latitude, longitude;
    char *latitude_line, *longitude_line;

    request.icao = 0xABCDEF;
    request.type = ADSB_TX_AIRBORNE_POSITION;
    request.data.position.latitude = expected_latitude;
    request.data.position.longitude = expected_longitude;
    request.data.position.altitude_ft = 10000;
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, interpolation, repeat,
        &result, error, sizeof(error)));
    assert(result.frame_count == 2);
    assert(txIqToDump1090U8(&result.iq, &u8, &u8_size,
        error, sizeof(error)) == TX_IQ_OK);
    if (receiver_peak > 0) {
        size_t j;
        for (j = 0; j < u8_size; j++)
            u8[j] = uhdRxSc16ToU8(
                result.iq.samples[j] ? receiver_peak : 0, rx_scale);
    }
    if (interpolation == 2) {
        size_t j;
        /* Model the 4 MS/s TX waveform sampled by the 2 MS/s RX path. */
        assert(u8_size % 4 == 0);
        for (j = 0; j < u8_size / 4; j++) {
            u8[j * 2] = u8[j * 4];
            u8[j * 2 + 1] = u8[j * 4 + 1];
        }
        u8_size /= 2;
    }

    iq_fd = mkstemp(iq_path);
    output_fd = mkstemp(output_path);
    assert(iq_fd >= 0 && output_fd >= 0);
    assert(write(iq_fd, u8, u8_size) == (ssize_t)u8_size);
    assert(close(iq_fd) == 0);
    free(u8);
    adsbTxResultFree(&result);

    child = fork();
    assert(child >= 0);
    if (child == 0) {
        assert(dup2(output_fd, STDOUT_FILENO) >= 0);
        close(output_fd);
        execl("./dump1090", "dump1090", "--ifile", iq_path,
            "--no-fix", NULL);
        _exit(127);
    }
    assert(waitpid(child, &status, 0) == child);
    assert(WIFEXITED(status) && WEXITSTATUS(status) == 0);
    assert(lseek(output_fd, 0, SEEK_SET) == 0);
    count = read(output_fd, output, sizeof(output) - 1);
    assert(count >= 0);
    output[count] = '\0';
    if (expect_decoded) {
        assert(strstr(output, "CRC: 000000 (ok)") != NULL);
        assert(strstr(output, "Position : waiting for matching even/odd CPR frames") != NULL);
        assert(strstr(output, "(not decoded)") == NULL);
        latitude_line = strstr(output, "    Latitude : ");
        longitude_line = strstr(output, "    Longitude: ");
        assert(latitude_line != NULL && longitude_line != NULL);
        assert(sscanf(latitude_line, "    Latitude : %lf deg", &latitude) == 1);
        assert(sscanf(longitude_line, "    Longitude: %lf deg", &longitude) == 1);
        assert(fabs(latitude - expected_latitude) < 0.001);
        assert(fabs(longitude - expected_longitude) < 0.001);
        printf("input=(%.5f, %.5f) decoded=(%.5f, %.5f) "
               "interpolation=%u repeat=%u rx-scale=%u\n",
            expected_latitude, expected_longitude, latitude, longitude,
            interpolation, repeat, rx_scale);
    } else {
        assert(strstr(output, "CRC: 000000 (ok)") == NULL);
        printf("weak sc16 peak=%d rx-scale=%u: no decoded frame\n",
            receiver_peak, rx_scale);
    }
    assert(close(output_fd) == 0);
    assert(unlink(iq_path) == 0);
    assert(unlink(output_path) == 0);
}

int main(void)
{
    assert(uhdRxSc16ToU8(320, 1) == 128);
    assert(uhdRxSc16ToU8(320, 4) == 132);
    assert(uhdRxSc16ToU8(32767, 16) == 255);
    assert(uhdRxSc16ToU8(-32768, 16) == 0);
    checkPosition(12.34, 56.78, 1, 1, 0, 1, 1);
    checkPosition(0.0, 0.0, 1, 1, 0, 1, 1);
    checkPosition(12.34, 56.78, 2, 100, 0, 1, 1);
    checkPosition(12.34, 56.78, 1, 1, 320, 1, 0);
    checkPosition(12.34, 56.78, 1, 1, 320, 4, 1);
    puts("ADS-B even/odd CPR position display tests passed");
    return 0;
}
