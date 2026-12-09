#ifndef DUMP1090_ADSB_TX_H
#define DUMP1090_ADSB_TX_H

#include <stddef.h>
#include <stdint.h>

#include "tx_iq.h"

#define ADSB_TX_FRAME_BYTES 14
#define ADSB_TX_MAX_FRAMES 2

enum adsbTxMessageType {
    ADSB_TX_AIRBORNE_POSITION = 1,
    ADSB_TX_IDENTIFICATION = 2,
    ADSB_TX_RAW_DF17 = 3
};

struct adsbTxRequest {
    uint32_t icao;
    enum adsbTxMessageType type;
    union {
        struct {
            double latitude;
            double longitude;
            int altitude_ft;
        } position;
        struct {
            char callsign[9];
            unsigned int category;
        } identification;
        struct {
            uint8_t frame[ADSB_TX_FRAME_BYTES];
        } raw;
    } data;
};

struct adsbTxResult {
    uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES];
    size_t frame_count;
    struct txIqBuffer iq;
    size_t base_sample_count;
    unsigned int interpolation;
    unsigned int repeat;
};

void adsbTxResultInit(struct adsbTxResult *result);
void adsbTxResultFree(struct adsbTxResult *result);

int adsbTxParseIcao(const char *text, uint32_t *icao,
    char *error, size_t error_size);
int adsbTxParseRawFrame(const char *text, uint32_t expected_icao,
    uint8_t frame[ADSB_TX_FRAME_BYTES], char *error, size_t error_size);

int adsbTxBuild(const struct adsbTxRequest *request,
    unsigned int interpolation, unsigned int repeat,
    struct adsbTxResult *result, char *error, size_t error_size);

int adsbTxWriteIq8s(const struct adsbTxResult *result, const char *path,
    char *error, size_t error_size);

void adsbTxFrameHex(const uint8_t frame[ADSB_TX_FRAME_BYTES],
    char output[ADSB_TX_FRAME_BYTES * 2 + 1]);
const char *adsbTxTypeName(enum adsbTxMessageType type);

#endif
