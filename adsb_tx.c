#include "adsb_tx.h"

#include <ctype.h>
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define ADSB_TX_CA 5
#define ADSB_TX_POSITION_TC 11
#define ADSB_TX_BASE_RATE 2000000U
#define ADSB_TX_AMPLITUDE_SC16 (127 * 256)
#define ADSB_TX_PI 3.14159265358979323846

static const char crc_generator[] = "1111111111111010000001001";

static void setError(char *error, size_t error_size, const char *message)
{
    if (error != NULL && error_size > 0)
        snprintf(error, error_size, "%s", message);
}

static void setFileError(char *error, size_t error_size,
    const char *operation, const char *path)
{
    if (error != NULL && error_size > 0)
        snprintf(error, error_size, "%s '%s': %s",
            operation, path, strerror(errno));
}

void adsbTxResultInit(struct adsbTxResult *result)
{
    if (result == NULL) return;
    memset(result, 0, sizeof(*result));
    txIqBufferInit(&result->iq);
}

void adsbTxResultFree(struct adsbTxResult *result)
{
    if (result == NULL) return;
    txIqBufferFree(&result->iq);
    memset(result->frames, 0, sizeof(result->frames));
    result->frame_count = 0;
    result->base_sample_count = 0;
    result->interpolation = 0;
    result->repeat = 0;
}

static int getBit(const uint8_t *bytes, size_t bit)
{
    return (bytes[bit / 8] >> (7 - bit % 8)) & 1;
}

static void toggleBit(uint8_t *bytes, size_t bit)
{
    bytes[bit / 8] ^= (uint8_t)(1U << (7 - bit % 8));
}

static void setBits(uint8_t *bytes, size_t first, size_t width, uint32_t value)
{
    size_t j;

    for (j = 0; j < width; j++) {
        size_t bit = first + width - 1 - j;
        if ((value >> j) & 1U)
            bytes[bit / 8] |= (uint8_t)(1U << (7 - bit % 8));
        else
            bytes[bit / 8] &= (uint8_t)~(1U << (7 - bit % 8));
    }
}

static void setCrc(uint8_t frame[ADSB_TX_FRAME_BYTES])
{
    uint8_t work[ADSB_TX_FRAME_BYTES];
    size_t i;
    size_t j;

    memcpy(work, frame, sizeof(work));
    work[11] = work[12] = work[13] = 0;
    for (i = 0; i < 88; i++) {
        if (!getBit(work, i)) continue;
        for (j = 0; j < 25; j++) {
            if (crc_generator[j] == '1') toggleBit(work, i + j);
        }
    }
    frame[11] = work[11];
    frame[12] = work[12];
    frame[13] = work[13];
}

static int crcIsValid(const uint8_t frame[ADSB_TX_FRAME_BYTES])
{
    uint8_t expected[ADSB_TX_FRAME_BYTES];

    memcpy(expected, frame, sizeof(expected));
    setCrc(expected);
    return memcmp(expected + 11, frame + 11, 3) == 0;
}

int adsbTxParseIcao(const char *text, uint32_t *icao,
    char *error, size_t error_size)
{
    char *end;
    unsigned long value;

    if (text == NULL || icao == NULL) {
        setError(error, error_size, "invalid ICAO argument");
        return 0;
    }
    while (isspace((unsigned char)*text)) text++;
    errno = 0;
    value = strtoul(text, &end, 16);
    while (isspace((unsigned char)*end)) end++;
    if (errno != 0 || end == text || *end != '\0' ||
        value == 0 || value > 0xFFFFFFUL) {
        setError(error, error_size,
            "ICAO must be 000001..FFFFFF (optional 0x prefix)");
        return 0;
    }
    *icao = (uint32_t)value;
    if (error != NULL && error_size > 0) error[0] = '\0';
    return 1;
}

static int hexDigit(int ch)
{
    if (ch >= '0' && ch <= '9') return ch - '0';
    if (ch >= 'a' && ch <= 'f') return ch - 'a' + 10;
    if (ch >= 'A' && ch <= 'F') return ch - 'A' + 10;
    return -1;
}

int adsbTxParseRawFrame(const char *text, uint32_t expected_icao,
    uint8_t frame[ADSB_TX_FRAME_BYTES], char *error, size_t error_size)
{
    char compact[ADSB_TX_FRAME_BYTES * 2 + 1];
    size_t used = 0;
    size_t j;
    uint32_t actual_icao;

    if (text == NULL || frame == NULL) {
        setError(error, error_size, "invalid raw frame argument");
        return 0;
    }
    while (*text != '\0') {
        if (isspace((unsigned char)*text) || *text == '*' || *text == ';') {
            text++;
            continue;
        }
        if (used >= sizeof(compact) - 1 || hexDigit((unsigned char)*text) < 0) {
            setError(error, error_size,
                "raw frame must contain exactly 28 hexadecimal digits");
            return 0;
        }
        compact[used++] = *text++;
    }
    compact[used] = '\0';
    if (used != ADSB_TX_FRAME_BYTES * 2) {
        setError(error, error_size,
            "raw frame must contain exactly 28 hexadecimal digits");
        return 0;
    }
    for (j = 0; j < ADSB_TX_FRAME_BYTES; j++) {
        frame[j] = (uint8_t)((hexDigit(compact[j * 2]) << 4) |
            hexDigit(compact[j * 2 + 1]));
    }
    if ((frame[0] >> 3) != 17) {
        setError(error, error_size, "raw frame must be DF17");
        return 0;
    }
    actual_icao = ((uint32_t)frame[1] << 16) |
        ((uint32_t)frame[2] << 8) | frame[3];
    if (actual_icao != expected_icao) {
        setError(error, error_size,
            "raw frame ICAO does not match the entered ICAO");
        return 0;
    }
    if (!crcIsValid(frame)) {
        setError(error, error_size, "raw frame CRC is invalid");
        return 0;
    }
    if (error != NULL && error_size > 0) error[0] = '\0';
    return 1;
}

static unsigned int encodeAltitude(int altitude_ft)
{
    unsigned int encoded = (unsigned int)(altitude_ft + 1000) / 25;
    unsigned int tmp1 = (encoded & 0xFF8U) << 1;

    return (encoded & 0x0FU) | tmp1 | (1U << 4);
}

static double positiveMod(double value, double divisor)
{
    double result = fmod(value, divisor);
    return result < 0 ? result + divisor : result;
}

static double cprNl(double latitude)
{
    double angle;
    double cosine;
    double value;

    if (fabs(latitude) >= 87.0) return 1.0;
    angle = ADSB_TX_PI / 30.0;
    cosine = cos(latitude * ADSB_TX_PI / 180.0);
    value = 1.0 - (1.0 - cos(angle)) / (cosine * cosine);
    if (value < -1.0) value = -1.0;
    if (value > 1.0) value = 1.0;
    return floor(2.0 * ADSB_TX_PI / acos(value));
}

static void cprEncode(double latitude, double longitude, int odd,
    unsigned int *encoded_latitude, unsigned int *encoded_longitude)
{
    const double scalar = 131072.0;
    double dlat = 360.0 / (60 - odd);
    double yz = floor(scalar * positiveMod(latitude, dlat) / dlat + 0.5);
    double dlon = 360.0 / fmax(cprNl(latitude) - odd, 1.0);
    double xz = floor(scalar * positiveMod(longitude, dlon) / dlon + 0.5);

    *encoded_latitude = (unsigned int)yz & 0x1FFFFU;
    *encoded_longitude = (unsigned int)xz & 0x1FFFFU;
}

static void initializeDf17(uint8_t frame[ADSB_TX_FRAME_BYTES], uint32_t icao)
{
    memset(frame, 0, ADSB_TX_FRAME_BYTES);
    frame[0] = (uint8_t)((17U << 3) | ADSB_TX_CA);
    frame[1] = (uint8_t)(icao >> 16);
    frame[2] = (uint8_t)(icao >> 8);
    frame[3] = (uint8_t)icao;
}

static void encodePositionFrame(uint8_t frame[ADSB_TX_FRAME_BYTES],
    uint32_t icao, int altitude_ft, double latitude, double longitude, int odd)
{
    unsigned int encoded_altitude = encodeAltitude(altitude_ft);
    unsigned int encoded_latitude;
    unsigned int encoded_longitude;

    cprEncode(latitude, longitude, odd, &encoded_latitude, &encoded_longitude);
    initializeDf17(frame, icao);
    frame[4] = (uint8_t)(ADSB_TX_POSITION_TC << 3);
    frame[5] = (uint8_t)(encoded_altitude >> 4);
    frame[6] = (uint8_t)(((encoded_altitude & 0x0FU) << 4) |
        ((unsigned int)odd << 2) | (encoded_latitude >> 15));
    frame[7] = (uint8_t)(encoded_latitude >> 7);
    frame[8] = (uint8_t)(((encoded_latitude & 0x7FU) << 1) |
        (encoded_longitude >> 16));
    frame[9] = (uint8_t)(encoded_longitude >> 8);
    frame[10] = (uint8_t)encoded_longitude;
    setCrc(frame);
}

static int callsignCode(int ch)
{
    ch = toupper((unsigned char)ch);
    if (ch >= 'A' && ch <= 'Z') return ch - 'A' + 1;
    if (ch >= '0' && ch <= '9') return ch;
    if (ch == ' ' || ch == '_') return 32;
    return -1;
}

static int encodeIdentification(
    const struct adsbTxRequest *request, uint8_t frame[ADSB_TX_FRAME_BYTES],
    char *error, size_t error_size)
{
    size_t length = strlen(request->data.identification.callsign);
    size_t j;

    if (length == 0 || length > 8) {
        setError(error, error_size, "callsign must contain 1..8 characters");
        return 0;
    }
    if (request->data.identification.category > 7) {
        setError(error, error_size, "emitter category must be 0..7");
        return 0;
    }
    initializeDf17(frame, request->icao);
    setBits(frame, 32, 5, 4);
    setBits(frame, 37, 3, request->data.identification.category);
    for (j = 0; j < 8; j++) {
        int code = j < length
            ? callsignCode(request->data.identification.callsign[j]) : 32;
        if (code < 0) {
            setError(error, error_size,
                "callsign supports only A-Z, 0-9, space, and underscore");
            return 0;
        }
        setBits(frame, 40 + j * 6, 6, (uint32_t)code);
    }
    setCrc(frame);
    return 1;
}

static int buildFrames(const struct adsbTxRequest *request,
    struct adsbTxResult *result, char *error, size_t error_size)
{
    if (request->icao == 0 || request->icao > 0xFFFFFFU) {
        setError(error, error_size, "ICAO is outside 000001..FFFFFF");
        return 0;
    }
    switch (request->type) {
    case ADSB_TX_AIRBORNE_POSITION:
        if (!isfinite(request->data.position.latitude) ||
            request->data.position.latitude < -90.0 ||
            request->data.position.latitude > 90.0) {
            setError(error, error_size, "latitude must be -90..90 degrees");
            return 0;
        }
        if (!isfinite(request->data.position.longitude) ||
            request->data.position.longitude < -180.0 ||
            request->data.position.longitude > 180.0) {
            setError(error, error_size, "longitude must be -180..180 degrees");
            return 0;
        }
        if (request->data.position.altitude_ft < -1000 ||
            request->data.position.altitude_ft > 50175 ||
            (request->data.position.altitude_ft + 1000) % 25 != 0) {
            setError(error, error_size,
                "altitude must be -1000..50175 feet in 25-foot steps");
            return 0;
        }
        encodePositionFrame(result->frames[0], request->icao,
            request->data.position.altitude_ft,
            request->data.position.latitude,
            request->data.position.longitude, 0);
        encodePositionFrame(result->frames[1], request->icao,
            request->data.position.altitude_ft,
            request->data.position.latitude,
            request->data.position.longitude, 1);
        result->frame_count = 2;
        return 1;
    case ADSB_TX_IDENTIFICATION:
        if (!encodeIdentification(
            request, result->frames[0], error, error_size)) return 0;
        result->frame_count = 1;
        return 1;
    case ADSB_TX_RAW_DF17:
        if ((request->data.raw.frame[0] >> 3) != 17 ||
            !crcIsValid(request->data.raw.frame)) {
            setError(error, error_size, "raw DF17 frame or CRC is invalid");
            return 0;
        }
        memcpy(result->frames[0], request->data.raw.frame,
            ADSB_TX_FRAME_BYTES);
        result->frame_count = 1;
        return 1;
    }
    setError(error, error_size, "unsupported ADS-B message type");
    return 0;
}

static void appendSample(int16_t *samples, size_t *position,
    int on, unsigned int interpolation)
{
    unsigned int j;
    int16_t value = on ? ADSB_TX_AMPLITUDE_SC16 : 0;

    for (j = 0; j < interpolation; j++) {
        samples[*position * 2] = value;
        samples[*position * 2 + 1] = value;
        (*position)++;
    }
}

static void appendSilence(int16_t *samples, size_t *position,
    size_t count, unsigned int interpolation)
{
    size_t j;
    for (j = 0; j < count; j++)
        appendSample(samples, position, 0, interpolation);
}

static void appendFrame(int16_t *samples, size_t *position,
    const uint8_t frame[ADSB_TX_FRAME_BYTES], unsigned int interpolation)
{
    const uint16_t preamble = 0xA140;
    size_t bit;

    for (bit = 0; bit < 16; bit++)
        appendSample(samples, position,
            (preamble >> (15 - bit)) & 1U, interpolation);
    for (bit = 0; bit < 112; bit++) {
        int one = getBit(frame, bit);
        appendSample(samples, position, one, interpolation);
        appendSample(samples, position, !one, interpolation);
    }
}

int adsbTxBuild(const struct adsbTxRequest *request,
    unsigned int interpolation, unsigned int repeat,
    struct adsbTxResult *result, char *error, size_t error_size)
{
    size_t base_samples;
    size_t samples_per_repeat;
    size_t total_samples;
    size_t position = 0;
    size_t r;
    size_t f;

    if (request == NULL || result == NULL || result->iq.samples != NULL ||
        result->iq.sample_count != 0 || interpolation == 0 || repeat == 0) {
        setError(error, error_size, "invalid ADS-B TX build argument");
        return 0;
    }
    if (!buildFrames(request, result, error, error_size)) return 0;

    base_samples = 384 + result->frame_count * (16 + 112 * 2) + 384;
    if (result->frame_count > 1)
        base_samples += (result->frame_count - 1) * 800;
    if (base_samples > SIZE_MAX / interpolation) {
        setError(error, error_size, "interpolated IQ is too large");
        return 0;
    }
    samples_per_repeat = base_samples * interpolation;
    if (samples_per_repeat > SIZE_MAX / repeat) {
        setError(error, error_size, "repeated IQ is too large");
        return 0;
    }
    total_samples = samples_per_repeat * repeat;
    if (total_samples > SIZE_MAX / (2 * sizeof(int16_t))) {
        setError(error, error_size, "IQ allocation is too large");
        return 0;
    }
    result->iq.samples = calloc(total_samples * 2, sizeof(int16_t));
    if (result->iq.samples == NULL) {
        setError(error, error_size, "allocating ADS-B IQ failed");
        return 0;
    }
    result->iq.sample_count = total_samples;
    result->base_sample_count = base_samples;
    result->interpolation = interpolation;
    result->repeat = repeat;

    for (r = 0; r < repeat; r++) {
        appendSilence(result->iq.samples, &position, 384, interpolation);
        for (f = 0; f < result->frame_count; f++) {
            if (f > 0)
                appendSilence(result->iq.samples, &position, 800,
                    interpolation);
            appendFrame(result->iq.samples, &position,
                result->frames[f], interpolation);
        }
        appendSilence(result->iq.samples, &position, 384, interpolation);
    }
    if (position != total_samples) {
        adsbTxResultFree(result);
        setError(error, error_size, "internal ADS-B IQ sample count mismatch");
        return 0;
    }
    if (error != NULL && error_size > 0) error[0] = '\0';
    return 1;
}

int adsbTxWriteIq8s(const struct adsbTxResult *result, const char *path,
    char *error, size_t error_size)
{
    FILE *file;
    int8_t buffer[4096];
    size_t components;
    size_t offset = 0;

    if (result == NULL || result->iq.samples == NULL ||
        result->iq.sample_count == 0 || path == NULL || path[0] == '\0') {
        setError(error, error_size, "invalid IQ output argument");
        return 0;
    }
    file = fopen(path, "wb");
    if (file == NULL) {
        setFileError(error, error_size, "opening IQ output", path);
        return 0;
    }
    components = result->iq.sample_count * 2;
    while (offset < components) {
        size_t count = components - offset;
        size_t j;
        if (count > sizeof(buffer)) count = sizeof(buffer);
        for (j = 0; j < count; j++)
            buffer[j] = (int8_t)(result->iq.samples[offset + j] / 256);
        if (fwrite(buffer, 1, count, file) != count) {
            setFileError(error, error_size, "writing IQ output", path);
            fclose(file);
            return 0;
        }
        offset += count;
    }
    if (fclose(file) != 0) {
        setFileError(error, error_size, "closing IQ output", path);
        return 0;
    }
    if (error != NULL && error_size > 0) error[0] = '\0';
    return 1;
}

void adsbTxFrameHex(const uint8_t frame[ADSB_TX_FRAME_BYTES],
    char output[ADSB_TX_FRAME_BYTES * 2 + 1])
{
    static const char hex[] = "0123456789ABCDEF";
    size_t j;

    for (j = 0; j < ADSB_TX_FRAME_BYTES; j++) {
        output[j * 2] = hex[frame[j] >> 4];
        output[j * 2 + 1] = hex[frame[j] & 0x0F];
    }
    output[ADSB_TX_FRAME_BYTES * 2] = '\0';
}

const char *adsbTxTypeName(enum adsbTxMessageType type)
{
    switch (type) {
    case ADSB_TX_AIRBORNE_POSITION: return "position";
    case ADSB_TX_IDENTIFICATION: return "identification";
    case ADSB_TX_RAW_DF17: return "raw-df17";
    }
    return "unknown";
}
