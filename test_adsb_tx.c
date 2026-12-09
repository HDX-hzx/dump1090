#include "adsb_tx.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static void testPositionVector(void)
{
    struct adsbTxRequest request;
    struct adsbTxResult result;
    char error[256];
    char even_hex[29];
    char odd_hex[29];

    memset(&request, 0, sizeof(request));
    request.icao = 0xABCDEF;
    request.type = ADSB_TX_AIRBORNE_POSITION;
    request.data.position.latitude = 12.34;
    request.data.position.longitude = 56.78;
    request.data.position.altitude_ft = 10000;
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, 2, 3, &result, error, sizeof(error)));
    assert(result.frame_count == 2);
    assert(result.base_sample_count == 2048);
    assert(result.iq.sample_count == 2048 * 2 * 3);
    adsbTxFrameHex(result.frames[0], even_hex);
    adsbTxFrameHex(result.frames[1], odd_hex);
    assert(strcmp(even_hex, "8DABCDEF5837803A064BB8C7D437") == 0);
    assert(strcmp(odd_hex, "8DABCDEF58378416EFFAF7D72697") == 0);
    adsbTxResultFree(&result);

    /* The RF option --tx-repeat 100 is one contiguous IQ buffer. */
    assert(adsbTxBuild(&request, 2, 100, &result, error, sizeof(error)));
    assert(result.frame_count == 2);
    assert(result.iq.sample_count == 409600);
    adsbTxResultFree(&result);
}

static void testKnownRawFrame(void)
{
    const char *hex = "*8DABCDEF5837703A064BB82E019E;";
    struct adsbTxRequest request;
    struct adsbTxResult result;
    char error[256];

    memset(&request, 0, sizeof(request));
    request.icao = 0xABCDEF;
    request.type = ADSB_TX_RAW_DF17;
    assert(adsbTxParseRawFrame(hex, request.icao, request.data.raw.frame,
        error, sizeof(error)));
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, 1, 1, &result, error, sizeof(error)));
    assert(result.frame_count == 1);
    assert(result.base_sample_count == 1008);
    assert(result.iq.sample_count == 1008);
    adsbTxResultFree(&result);
    assert(!adsbTxParseRawFrame(
        "8DABCDEF5837703A064BB82E019F", 0xABCDEF,
        request.data.raw.frame, error, sizeof(error)));
}

static void testIdentification(void)
{
    struct adsbTxRequest request;
    struct adsbTxResult result;
    char error[256];

    memset(&request, 0, sizeof(request));
    request.icao = 0x4B9696;
    request.type = ADSB_TX_IDENTIFICATION;
    strcpy(request.data.identification.callsign, "TEST123");
    request.data.identification.category = 1;
    adsbTxResultInit(&result);
    assert(adsbTxBuild(&request, 2, 2, &result, error, sizeof(error)));
    assert(result.frame_count == 1);
    assert((result.frames[0][0] >> 3) == 17);
    assert((result.frames[0][4] >> 3) == 4);
    assert(result.iq.sample_count == 1008 * 2 * 2);
    adsbTxResultFree(&result);
}

int main(void)
{
    uint32_t icao;
    char error[128];

    assert(adsbTxParseIcao("0xABCDEF", &icao, error, sizeof(error)));
    assert(icao == 0xABCDEF);
    assert(!adsbTxParseIcao("1000000", &icao, error, sizeof(error)));
    testPositionVector();
    testKnownRawFrame();
    testIdentification();
    puts("ADS-B TX encoding and IQ modulation tests passed");
    return 0;
}
