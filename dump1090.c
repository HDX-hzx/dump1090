/* Mode1090, a Mode S messages decoder for RTLSDR devices.
 *
 * Copyright (C) 2012 by Salvatore Sanfilippo <antirez@gmail.com>
 *
 * All rights reserved.
 * 
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are
 * met:
 * 
 *  *  Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *
 *  *  Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 * 
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <pthread.h>
#include <stdint.h>
#include <limits.h>
#include <errno.h>
#include <unistd.h>
#include <math.h>
#include <sys/time.h>
#include <signal.h>
#include <fcntl.h>
#include <ctype.h>
#include <sys/stat.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <time.h>
#include "rtl-sdr.h"
#include <stdbool.h>
#include "lifecycle.h"
#include "tx_async.h"
#include "tx_worker.h"
#include "tx_iq.h"
#include "tx_queue.h"
#include "adsb_tx.h"
#include "interactive_tx.h"
#include "rx_group.h"
#include "rx_iq.h"
#include "terminal_style.h"
#include <uhd.h>
#include "anet.h"

#define MODES_DEFAULT_RATE         2000000
#define MODES_DEFAULT_FREQ         1090000000
#define MODES_DEFAULT_TX_GAIN      0.0
#define MODES_TX_SEND_TIMEOUT      1.0
#define MODES_TX_MAX_TIMEOUTS      3
#define MODES_TX_ASYNC_POLL_TIMEOUT 0.0
#define MODES_TX_ASYNC_DRAIN_TIMEOUT 0.05
#define MODES_TX_ASYNC_DRAIN_SECONDS 0.5
#define MODES_RX_GROUP_SETTLE_SECONDS 1.5
#define MODES_TX_TEST_INTERVAL_SECONDS 1.0
#define MODES_TX_TEST_MAX_SECONDS 3600
#define MODES_DEFAULT_WIDTH        1000
#define MODES_DEFAULT_HEIGHT       700
#define MODES_ASYNC_BUF_NUMBER     12
#define MODES_DATA_LEN             (16*16384)   /* 256k */
#define MODES_AUTO_GAIN            -100         /* Use automatic gain. */
#define MODES_MAX_GAIN             999999       /* Use max available gain. */

#define MODES_PREAMBLE_US 8       /* microseconds */
#define MODES_LONG_MSG_BITS 112
#define MODES_SHORT_MSG_BITS 56
#define MODES_FULL_LEN (MODES_PREAMBLE_US+MODES_LONG_MSG_BITS)
#define MODES_OVERLAP_BYTES ((MODES_FULL_LEN-1)*4)
#define MODES_LONG_MSG_BYTES (112/8)
#define MODES_SHORT_MSG_BYTES (56/8)

#define MODES_ICAO_CACHE_LEN 1024 /* Power of two required. */
#define MODES_ICAO_CACHE_TTL 60   /* Time to live of cached addresses. */
#define MODES_UNIT_FEET 0
#define MODES_UNIT_METERS 1

#define MODES_MAX_BITERRORS 2     /* Maximum correctable bit errors. */
/* Number of entries in error syndrome table:
 * Single bit errors: 107 (bits 5-111)
 * Two-bit errors: 107*106/2 = 5671
 * Total: 5778 */
#define NERRORINFO 5778

#define MODES_DEBUG_DEMOD (1<<0)
#define MODES_DEBUG_DEMODERR (1<<1)
#define MODES_DEBUG_BADCRC (1<<2)
#define MODES_DEBUG_GOODCRC (1<<3)
#define MODES_DEBUG_NOPREAMBLE (1<<4)
#define MODES_DEBUG_NET (1<<5)
#define MODES_DEBUG_JS (1<<6)

/* When debug is set to MODES_DEBUG_NOPREAMBLE, the first sample must be
 * at least greater than a given level for us to dump the signal. */
#define MODES_DEBUG_NOPREAMBLE_LEVEL 25

#define MODES_INTERACTIVE_REFRESH_TIME 250      /* Milliseconds */
#define MODES_INTERACTIVE_ROWS 15               /* Rows on screen */
#define MODES_INTERACTIVE_TTL 60                /* TTL before being removed */

#define MODES_NET_MAX_FD 1024
#define MODES_NET_OUTPUT_SBS_PORT 30003
#define MODES_NET_OUTPUT_RAW_PORT 30002
#define MODES_NET_INPUT_RAW_PORT 30001
#define MODES_NET_HTTP_PORT 8080
#define MODES_CLIENT_BUF_SIZE 1024
#define MODES_NET_SNDBUF_SIZE (1024*64)

#define MODES_NOTUSED(V) ((void) V)


#define MODES_INPUT_RTLSDR 0
#define MODES_INPUT_UHD    1

/* Structure used to describe a networking client. */
struct client {
    int fd;         /* File descriptor. */
    int service;    /* TCP port the client is connected to. */
    char buf[MODES_CLIENT_BUF_SIZE+1];    /* Read buffer. */
    int buflen;                         /* Amount of data on buffer. */
};

struct uhdRxStats {
    uint64_t samples;
    uint64_t overflows;
    uint64_t timeouts;
    uint64_t dropped_blocks;
    int32_t peak_component;
    uint64_t clipped_components;
    double started_at;
    double last_report_at;
    uint64_t samples_at_last_report;
};

/* Structure used to describe an aircraft in iteractive mode. */
struct aircraft {
    uint32_t addr;      /* ICAO address */
    char hexaddr[7];    /* Printable ICAO address */
    char flight[9];     /* Flight number */
    int altitude;       /* Altitude */
    int speed;          /* Velocity computed from EW and NS components. */
    int track;          /* Angle of flight. */
    time_t seen;        /* Time at which the last packet was received. */
    long messages;      /* Number of Mode S messages received. */
    /* Encoded latitude and longitude as extracted by odd and even
     * CPR encoded messages. */
    int odd_cprlat;
    int odd_cprlon;
    int even_cprlat;
    int even_cprlon;
    double lat, lon;    /* Coordinated obtained from CPR encoded data. */
    long long odd_cprtime, even_cprtime;
    struct aircraft *next; /* Next aircraft in our linked list. */
};

/* Program global state. */
struct {
    /* Internal state */
    pthread_t reader_thread;
    pthread_mutex_t data_mutex;     /* Mutex to synchronize buffer access. */
    pthread_cond_t data_cond;       /* Conditional variable associated. */
    int data_sync_initialized;
    struct modesLifecycle lifecycle;
    int lifecycle_initialized;
    unsigned char *data;            /* Raw IQ samples buffer */
    uint16_t *magnitude;            /* Magnitude vector */
    uint32_t data_len;              /* Buffer length. */
    int fd;                         /* --ifile option file descriptor. */
    int data_ready;                 /* Data ready to be processed. */
    uint32_t *icao_cache;           /* Recently seen ICAO addresses cache. */
    uint16_t *maglut;               /* I/Q -> Magnitude lookup table. */
    volatile sig_atomic_t exit;     /* Set only by the signal handler. */
    volatile sig_atomic_t exit_signal;
    volatile sig_atomic_t winch;

    /* RTLSDR */
    int dev_index;
    int gain;
    int enable_agc;
    rtlsdr_dev_t *dev;
    int freq;
    int ppm_error;

    /* Networking */
    char aneterr[ANET_ERR_LEN];
    struct client *clients[MODES_NET_MAX_FD]; /* Our clients. */
    int maxfd;                      /* Greatest fd currently active. */

    /* UHD */
    int input_type;
    char *uhd_args;
    size_t uhd_channel;
    char *uhd_antenna;
    double uhd_bandwidth;
    int uhd_stats_interval;
    unsigned int uhd_rx_scale;
    uhd_usrp_handle usrp;
    uhd_rx_streamer_handle rx_streamer;
    uhd_rx_metadata_handle rx_metadata;
    int uhd_reader_error;
    struct uhdRxStats rx_stats;

    /* UHD TX. TX owns its streamer and metadata; future TX data-path state
     * (thread and buffers) must remain separate from the RX data path.  TX独立状态*/
    int tx_enabled;
    size_t tx_channel;
    char *tx_antenna;
    double tx_rate;
    double tx_freq;
    double tx_bandwidth;
    double tx_gain;
    uhd_tx_streamer_handle tx_streamer;
    uhd_tx_metadata_handle tx_metadata;
    uhd_tx_metadata_handle tx_sob_metadata;
    uhd_tx_metadata_handle tx_eob_metadata;
    uhd_async_metadata_handle tx_async_metadata;
    pthread_t tx_thread;
    int tx_thread_started;
    size_t tx_burst_samples;
    enum txWorkerSource tx_source;
    char *tx_iq_filename;
    struct txIqBuffer tx_iq_buffer;
    struct txTaskQueue tx_queue;
    int tx_queue_initialized;
    uint64_t tx_tasks_completed;

    /* Interactive ADS-B TX console. */
    int tx_console_enabled;
    unsigned int tx_repeat;
    unsigned int tx_test_duration;
    char *tx_iq_dir;
    struct interactiveTxSession tx_console;
    int tx_console_initialized;
    int uhd_tx_error;
    struct uhdTxStats tx_stats;
    int tx_stats_valid;

    int sbsos;                      /* SBS output listening socket. */
    int ros;                        /* Raw output listening socket. */
    int ris;                        /* Raw input listening socket. */
    int https;                      /* HTTP listening socket. */

    /* Configuration */
    char *filename;                 /* Input form file, --ifile option. */
    int loop;                       /* Read input file again and again. */
    int fix_errors;                 /* Single bit error correction if true. */
    int check_crc;                  /* Only display messages with good CRC. */
    int raw;                        /* Raw output format. */
    int debug;                      /* Debugging mode. */
    int net;                        /* Enable networking. */
    int net_only;                   /* Enable just networking. */
    int interactive;                /* Interactive mode */
    int interactive_rows;           /* Interactive mode: max number of rows. */
    int interactive_ttl;            /* Interactive mode: TTL before deletion. */
    int stats;                      /* Print stats at exit in --ifile mode. */
    int onlyaddr;                   /* Print only ICAO addresses. */
    int metric;                     /* Use metric units. */
    int aggressive;                 /* Aggressive detection algorithm. */

    /* Interactive mode */
    struct aircraft *aircrafts;
    long long interactive_last_update;  /* Last screen update in milliseconds */

    /* Statistics */
    long long stat_valid_preamble;
    long long stat_demodulated;
    long long stat_goodcrc;
    long long stat_badcrc;
    long long stat_fixed;
    long long stat_single_bit_fix;
    long long stat_two_bits_fix;
    long long stat_http_requests;
    long long stat_sbs_connections;
    long long stat_out_of_phase;

    /* Reference location for surface position decoding.
     *
     * CPR (Compact Position Reporting) for surface positions works differently
     * than airborne positions: it uses a smaller coordinate range and requires
     * a reference position to resolve ambiguity. Instead of asking users to
     * configure their location, we automatically compute it by averaging all
     * successfully decoded airborne positions. Since surface decoding only
     * requires the reference to be within 45 nautical miles, even a rough
     * average of overflying aircraft positions works well. */
    double ref_lat, ref_lon;    /* Reference latitude and longitude. */
    int ref_count;              /* Number of positions used in the average. */
} Modes;

/* The struct we use to store information about a decoded message. */
struct modesMessage {
    /* Generic fields */
    unsigned char msg[MODES_LONG_MSG_BYTES]; /* Binary message. */
    int msgbits;                /* Number of bits in message */
    int msgtype;                /* Downlink format # */
    int crcok;                  /* True if CRC was valid */
    uint32_t crc;               /* Message CRC */
    int errorbit;               /* Bit corrected. -1 if no bit corrected. */
    int aa1, aa2, aa3;          /* ICAO Address bytes 1 2 and 3 */
    int phase_corrected;        /* True if phase correction was applied. */

    /* DF 11 */
    int ca;                     /* Responder capabilities. */
    int iid;                    /* Interrogator Identifier (IID). */

    /* DF 17, 18 */
    int metype;                 /* Extended squitter message type. */
    int mesub;                  /* Extended squitter message subtype. */
    int heading_is_valid;
    int heading;
    int aircraft_type;
    int fflag;                  /* 1 = Odd, 0 = Even CPR message. */
    int tflag;                  /* UTC synchronized? */
    int raw_latitude;           /* Non decoded latitude */
    int raw_longitude;          /* Non decoded longitude */
    int position_valid;         /* This message has a resolved position. */
    double latitude, longitude; /* Degrees, filled after CPR processing. */
    char flight[9];             /* 8 chars flight number. */
    int ew_dir;                 /* 0 = East, 1 = West. */
    int ew_velocity;            /* E/W velocity. */
    int ns_dir;                 /* 0 = North, 1 = South. */
    int ns_velocity;            /* N/S velocity. */
    int vert_rate_source;       /* Vertical rate source. */
    int vert_rate_sign;         /* Vertical rate sign. */
    int vert_rate;              /* Vertical rate. */
    int velocity;               /* Computed from EW and NS velocity. */

    /* DF 17, 18: Surface position (metype 5-8). */
    int movement;               /* Ground speed encoded value (0-124). */
    int movement_valid;         /* Movement field contains valid data. */
    int ground_track;           /* Ground track angle (0-360 degrees). */
    int ground_track_valid;     /* Ground track field contains valid data. */

    /* DF4, DF5, DF20, DF21 */
    int fs;                     /* Flight status for DF4,5,20,21 */
    int dr;                     /* Request extraction of downlink request. */
    int um;                     /* Request extraction of downlink request. */
    int identity;               /* 13 bits identity (Squawk). */

    /* Fields used by multiple message types. */
    int altitude, unit;
};

/* Console display state is independent of TX FIFO ownership and RF timing. */
static pthread_mutex_t rx_group_mutex = PTHREAD_MUTEX_INITIALIZER;
struct rxConsoleState {
    struct rxGroup group;
    struct modesMessage samples[ADSB_TX_MAX_FRAMES];
    int have_sample[ADSB_TX_MAX_FRAMES];
    uint64_t other_valid_df17;
    uint64_t iq_blocks;
    uint64_t rail_components;
    unsigned int peak_u8_offset;
    long long valid_preambles_start;
    long long goodcrc_start;
    long long valid_preambles_seen;
    long long goodcrc_seen;
    int test_mode;
    int test_stop_requested;
    int test_manual_stop;
    uint64_t test_bursts_started;
    uint64_t test_bursts_completed;
    uint64_t test_sent_samples;
    uint64_t test_burst_acks;
    uint64_t rx_valid_messages;
    uint64_t bad_crc_candidates;
    double test_started_at;
    double test_finished_at;
    double test_last_report_at;
    double last_bad_print_at;
};
static struct rxConsoleState RxConsole;

/* Structure for error syndrome lookup table entries. */
struct errorinfo {
    uint32_t syndrome;          /* CRC syndrome for this error pattern. */
    int bits;                   /* Number of bit errors (1 or 2). */
    int pos[MODES_MAX_BITERRORS]; /* Bit positions to correct. */
};

/* Error syndrome lookup table, sorted by syndrome for binary search. */
struct errorinfo bitErrorTable[NERRORINFO];

void interactiveShowData(void);
struct aircraft* interactiveReceiveData(struct modesMessage *mm);
void modesSendRawOutput(struct modesMessage *mm);
void modesSendSBSOutput(struct modesMessage *mm, struct aircraft *a);
void useModesMessage(struct modesMessage *mm);
int fixBitErrors(unsigned char *msg, int bits, int maxfix, int *fixedbits);
void modesInitErrorInfo(void);
int modesMessageLenByType(int type);
void sigWinchCallback(int sig);
int getTermRows();
int decodeCPRSurface(struct aircraft *a, int fflag, int raw_lat, int raw_lon);
int decodeMovementField(int movement);

/* ============================= Utility functions ========================== */

static long long mstime(void) {
    struct timeval tv;
    long long mst;

    gettimeofday(&tv, NULL);
    mst = ((long long)tv.tv_sec)*1000;
    mst += tv.tv_usec/1000;
    return mst;
}

static double monotonicSeconds(void) {
    struct timespec ts;

    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1000000000.0;
}

static int shutdownRequested(void) {
    return Modes.lifecycle_initialized &&
        modesLifecycleShutdownRequested(&Modes.lifecycle);
}

static void requestShutdown(enum modesShutdownReason reason) {
    if (Modes.lifecycle_initialized)
        modesLifecycleRequestShutdown(&Modes.lifecycle, reason);
    if (Modes.tx_queue_initialized)
        txTaskQueueStop(&Modes.tx_queue);
}

static void wakeDecoder(void) {
    if (!Modes.data_sync_initialized) return;
    pthread_mutex_lock(&Modes.data_mutex);
    pthread_cond_broadcast(&Modes.data_cond);
    pthread_mutex_unlock(&Modes.data_mutex);
}

static void processPendingSignal(void) {
    sig_atomic_t signal_number = Modes.exit_signal;

    if (!Modes.exit) return;
    requestShutdown(modesShutdownReasonForSignal((int)signal_number));
}

static void decoderWaitDeadline(struct timespec *deadline) {
    clock_gettime(CLOCK_REALTIME, deadline);
    deadline->tv_nsec += 100000000L;
    if (deadline->tv_nsec >= 1000000000L) {
        deadline->tv_sec++;
        deadline->tv_nsec -= 1000000000L;
    }
}

static void reportUHDStats(struct uhdRxStats *stats, int final) {
    double now = monotonicSeconds();
    double elapsed;
    uint64_t samples;

    if (final) {
        elapsed = now - stats->started_at;
        samples = stats->samples;
    } else {
        elapsed = now - stats->last_report_at;
        samples = stats->samples - stats->samples_at_last_report;
    }
    terminalPrint(stderr, TERM_GRAY,
        "UHD RX %s: elapsed=%.1f s samples=%llu rate=%.3f MS/s "
        "overflows=%llu timeouts=%llu dropped-blocks=%llu "
        "peak-sc16=%d clipped-components=%llu\n",
        final ? "summary" : "stats", now - stats->started_at,
        (unsigned long long)stats->samples,
        elapsed > 0 ? samples / elapsed / 1000000.0 : 0.0,
        (unsigned long long)stats->overflows,
        (unsigned long long)stats->timeouts,
        (unsigned long long)stats->dropped_blocks, stats->peak_component,
        (unsigned long long)stats->clipped_components);
    stats->last_report_at = now;
    stats->samples_at_last_report = stats->samples;
}
static void maybeReportUHDStats(struct uhdRxStats *stats) {
    /* The final summary remains available without interrupting the prompt. */
    if (!Modes.tx_console_enabled && Modes.uhd_stats_interval > 0 &&
        monotonicSeconds() - stats->last_report_at >= Modes.uhd_stats_interval) {
        reportUHDStats(stats, 0);
    }
}


/* =============================== Initialization =========================== */

void modesInitConfig(void) {
    Modes.gain = MODES_MAX_GAIN;
    Modes.dev_index = 0;
    Modes.enable_agc = 0;
    Modes.freq = MODES_DEFAULT_FREQ;
    Modes.filename = NULL;
    Modes.fix_errors = 1;
    Modes.check_crc = 1;
    Modes.raw = 0;
    Modes.net = 0;
    Modes.net_only = 0;
    Modes.onlyaddr = 0;
    Modes.debug = 0;
    Modes.interactive = 0;
    Modes.interactive_rows = MODES_INTERACTIVE_ROWS;
    Modes.interactive_ttl = MODES_INTERACTIVE_TTL;
    Modes.aggressive = 0;
    Modes.interactive_rows = getTermRows();
    Modes.loop = 0;
    Modes.ppm_error = 0;
    Modes.input_type = MODES_INPUT_RTLSDR;
    Modes.uhd_args = strdup("");
    Modes.uhd_channel = 0;
    Modes.uhd_antenna = NULL;
    Modes.uhd_bandwidth = 0;
    Modes.uhd_stats_interval = 10;
    Modes.uhd_rx_scale = 1;
    Modes.usrp = NULL;
    Modes.rx_streamer = NULL;
    Modes.rx_metadata = NULL;
    Modes.tx_enabled = 0;
    Modes.tx_channel = 0;
    Modes.tx_antenna = NULL;
    Modes.tx_rate = MODES_DEFAULT_RATE;
    Modes.tx_freq = MODES_DEFAULT_FREQ;
    Modes.tx_bandwidth = 0;
    Modes.tx_gain = MODES_DEFAULT_TX_GAIN;
    Modes.tx_streamer = NULL;
    Modes.tx_metadata = NULL;
    Modes.tx_sob_metadata = NULL;
    Modes.tx_eob_metadata = NULL;
    Modes.tx_async_metadata = NULL;
    Modes.tx_thread_started = 0;
    Modes.tx_burst_samples = 0;
    Modes.tx_source = TX_SOURCE_ZERO;
    Modes.tx_iq_filename = NULL;
    txIqBufferInit(&Modes.tx_iq_buffer);
    Modes.uhd_tx_error = 0;
    Modes.tx_stats_valid = 0;
    Modes.tx_queue_initialized = 0;
    Modes.tx_tasks_completed = 0;
    Modes.tx_console_enabled = 0;
    Modes.tx_repeat = 100;
    Modes.tx_test_duration = 0;
    Modes.tx_iq_dir = strdup("tx_iq");
    Modes.tx_console_initialized = 0;
    Modes.fd = -1;
    Modes.sbsos = Modes.ros = Modes.ris = Modes.https = -1;
    Modes.exit_signal = 0;
}

void modesInit(void) {
    int i, q;
    int error;

    error = modesLifecycleInit(&Modes.lifecycle);
    if (error != 0) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Initializing lifecycle state failed: %s\n",
            strerror(error));
        exit(1);
    }
    Modes.lifecycle_initialized = 1;
    pthread_mutex_init(&Modes.data_mutex,NULL);
    pthread_cond_init(&Modes.data_cond,NULL);
    Modes.data_sync_initialized = 1;
    /* We add a full message minus a final bit to the length, so that we
     * can carry the remaining part of the buffer that we can't process
     * in the message detection loop, back at the start of the next data
     * to process. This way we are able to also detect messages crossing
     * two reads. */
    Modes.data_len = MODES_DATA_LEN + MODES_OVERLAP_BYTES;
    Modes.data_ready = 0;
    /* Allocate the ICAO address cache. We use two uint32_t for every
     * entry because it's a addr / timestamp pair for every entry. */
    Modes.icao_cache = malloc(sizeof(uint32_t)*MODES_ICAO_CACHE_LEN*2);
    memset(Modes.icao_cache,0,sizeof(uint32_t)*MODES_ICAO_CACHE_LEN*2);
    Modes.aircrafts = NULL;
    Modes.interactive_last_update = 0;
    if ((Modes.data = malloc(Modes.data_len)) == NULL ||
        (Modes.magnitude = malloc(Modes.data_len*2)) == NULL) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Out of memory allocating data buffer.\n");
        exit(1);
    }
    memset(Modes.data,127,Modes.data_len);

    /* Populate the I/Q -> Magnitude lookup table. It is used because
     * sqrt or round may be expensive and performance may vary a lot
     * depending on the libc used.
     *
     * Note that we don't need to fill the table for negative values, as
     * we square both i and q to take the magnitude. So the maximum absolute
     * value of i and q is 128, thus the maximum magnitude we get is:
     *
     * sqrt(128*128+128*128) = ~181.02
     *
     * Then, to retain the full resolution and be able to distinguish among
     * every pair of I/Q values, we scale this range from the float range
     * 0-181 to the uint16_t range of 0-65536 by multiplying for 360. */
    Modes.maglut = malloc(129*129*2);
    for (i = 0; i <= 128; i++) {
        for (q = 0; q <= 128; q++) {
            Modes.maglut[i*129+q] = round(sqrt(i*i+q*q)*360);
        }
    }

    /* Statistics */
    Modes.stat_valid_preamble = 0;
    Modes.stat_demodulated = 0;
    Modes.stat_goodcrc = 0;
    Modes.stat_badcrc = 0;
    Modes.stat_fixed = 0;
    Modes.stat_single_bit_fix = 0;
    Modes.stat_two_bits_fix = 0;
    Modes.stat_http_requests = 0;
    Modes.stat_sbs_connections = 0;
    Modes.stat_out_of_phase = 0;
    Modes.exit = 0;
    Modes.exit_signal = 0;

    /* Initialize error correction syndrome table. */
    modesInitErrorInfo();
}

/* =============================== RTLSDR handling ========================== */

void modesInitRTLSDR(void) {
    int j;
    int device_count;
    char vendor[256], product[256], serial[256];

    device_count = rtlsdr_get_device_count();
    if (!device_count) {
        terminalPrint(stderr, TERM_RED, "[ERROR] No supported RTLSDR devices found.\n");
        exit(1);
    }

    terminalPrint(stderr, TERM_CYAN, "\n----- Device initialization -----\n");
    terminalPrint(stderr, TERM_CYAN, "Found %d device(s):\n", device_count);
    for (j = 0; j < device_count; j++) {
        rtlsdr_get_device_usb_strings(j, vendor, product, serial);
        terminalPrint(stderr, TERM_CYAN, "%d: %s, %s, SN: %s %s\n", j, vendor, product, serial,
            (j == Modes.dev_index) ? "(currently selected)" : "");
    }

    if (rtlsdr_open(&Modes.dev, Modes.dev_index) < 0) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Error opening the RTLSDR device: %s\n",
            strerror(errno));
        exit(1);
    }

    /* Set gain, frequency, sample rate, and reset the device. */
    rtlsdr_set_tuner_gain_mode(Modes.dev,
        (Modes.gain == MODES_AUTO_GAIN) ? 0 : 1);
    if (Modes.gain != MODES_AUTO_GAIN) {
        if (Modes.gain == MODES_MAX_GAIN) {
            /* Find the maximum gain available. */
            int numgains;
            int gains[100];

            numgains = rtlsdr_get_tuner_gains(Modes.dev, gains);
            Modes.gain = gains[numgains-1];
            terminalPrint(stderr, TERM_CYAN, "Max available gain is: %.2f\n", Modes.gain/10.0);
        }
        rtlsdr_set_tuner_gain(Modes.dev, Modes.gain);
        terminalPrint(stderr, TERM_CYAN, "Setting gain to: %.2f\n", Modes.gain/10.0);
    } else {
        terminalPrint(stderr, TERM_CYAN, "Using automatic gain control.\n");
    }
    rtlsdr_set_freq_correction(Modes.dev, Modes.ppm_error);
    if (Modes.enable_agc) rtlsdr_set_agc_mode(Modes.dev, 1);
    rtlsdr_set_center_freq(Modes.dev, Modes.freq);
    rtlsdr_set_sample_rate(Modes.dev, MODES_DEFAULT_RATE);
    rtlsdr_reset_buffer(Modes.dev);
    terminalPrint(stderr, TERM_CYAN, "Gain reported by device: %.2f\n",
        rtlsdr_get_tuner_gain(Modes.dev)/10.0);
}
static int uhdCheck(uhd_error error, const char *operation) {
    char message[512];

    if (error == UHD_ERROR_NONE) return 0;
    uhd_get_last_error(message, sizeof(message));
    terminalPrint(stderr, TERM_RED, "[ERROR] %s failed: %s\n", operation, message);
    return -1;
}

#define UHD_INIT(call, operation) do { \
    if (uhdCheck((call), (operation)) != 0) return -1; \
} while (0)

/* UHD channel indexes follow the active subdevice order. Query the selected
 * subdevice before naming a B2xx front-panel connector. */
static const char *b2xxPort(const char *mboard, const char *subdev,
    size_t channel, const char *antenna, int tx)
{
    const char *selected;
    size_t index;

    if (mboard == NULL || subdev == NULL || antenna == NULL ||
        (strstr(mboard, "B2") == NULL && strstr(mboard, "b2") == NULL))
        return "unknown";
    selected = subdev;
    for (index = 0; index < channel; index++) {
        selected = strchr(selected, ' ');
        if (selected == NULL) return "unknown";
        while (*selected == ' ') selected++;
    }
    if (selected[0] != 'A' || selected[1] != ':' ||
        (selected[2] != 'A' && selected[2] != 'B') ||
        (selected[3] != ' ' && selected[3] != '\0'))
        return "unknown";
    if (tx)
        return strcmp(antenna, "TX/RX") == 0
            ? (selected[2] == 'A' ? "TRXA" : "TRXB") : "unknown";
    if (strcmp(antenna, "RX2") == 0)
        return selected[2] == 'A' ? "RXA" : "RXB";
    if (strcmp(antenna, "TX/RX") == 0)
        return selected[2] == 'A' ? "TRXA" : "TRXB";
    return "unknown";
}

static void printUhdPort(size_t channel, const char *antenna, int tx)
{
    if (tx) {
        uhd_usrp_tx_info_t info = {0};
        if (uhd_usrp_get_tx_info(Modes.usrp, channel, &info) == UHD_ERROR_NONE) {
            terminalPrint(stderr, TERM_CYAN,
                "UHD TX port: channel=%zu subdev-order=%s antenna=%s physical=%s\n",
                channel, info.tx_subdev_spec ? info.tx_subdev_spec : "unknown",
                antenna, b2xxPort(info.mboard_name, info.tx_subdev_spec,
                    channel, antenna, 1));
            uhd_usrp_tx_info_free(&info);
            return;
        }
    } else {
        uhd_usrp_rx_info_t info = {0};
        if (uhd_usrp_get_rx_info(Modes.usrp, channel, &info) == UHD_ERROR_NONE) {
            terminalPrint(stderr, TERM_CYAN,
                "UHD RX port: channel=%zu subdev-order=%s antenna=%s physical=%s\n",
                channel, info.rx_subdev_spec ? info.rx_subdev_spec : "unknown",
                antenna, b2xxPort(info.mboard_name, info.rx_subdev_spec,
                    channel, antenna, 0));
            uhd_usrp_rx_info_free(&info);
            return;
        }
    }
    terminalPrint(stderr, TERM_CYAN,
        "UHD %s port: channel=%zu antenna=%s physical=unknown\n",
        tx ? "TX" : "RX", channel, antenna);
}

static int modesInitUHDRX(void) {
    size_t channel = Modes.uhd_channel;
    size_t channels[] = {channel};
    double actual_rate;
    double actual_freq;
    double actual_gain;
    double actual_bandwidth;
    char actual_antenna[128];
    uhd_tune_request_t tune_request = {
        .target_freq = (double)Modes.freq,
        .rf_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO,
        .rf_freq = 0,
        .dsp_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO,
        .dsp_freq = 0,
        .args = ""
    };
    uhd_tune_result_t tune_result;
    uhd_stream_args_t stream_args = {
        .cpu_format = "sc16",
        .otw_format = "sc16",
        .args = "",
        .channel_list = channels,
        .n_channels = 1
    };

    UHD_INIT(uhd_usrp_set_rx_rate(Modes.usrp, MODES_DEFAULT_RATE, channel),
        "Setting UHD RX sample rate");
    UHD_INIT(uhd_usrp_get_rx_rate(Modes.usrp, channel, &actual_rate),
        "Reading UHD RX sample rate");
    if (fabs(actual_rate - MODES_DEFAULT_RATE) > MODES_DEFAULT_RATE * 1e-4) {
        terminalPrint(stderr, TERM_RED,
            "[ERROR] UHD coerced RX rate to %.0f S/s; dump1090 requires 2000000 S/s.\n",
            actual_rate);
        return -1;
    }

    UHD_INIT(uhd_usrp_set_rx_freq(
        Modes.usrp, &tune_request, channel, &tune_result),
        "Tuning UHD RX frequency");

    if (Modes.uhd_bandwidth > 0) {
        UHD_INIT(uhd_usrp_set_rx_bandwidth(
            Modes.usrp, Modes.uhd_bandwidth, channel),
            "Setting UHD RX bandwidth");
    }
    if (Modes.uhd_antenna != NULL) {
        UHD_INIT(uhd_usrp_set_rx_antenna(
            Modes.usrp, Modes.uhd_antenna, channel),
            "Setting UHD RX antenna");
    }

    if (Modes.enable_agc || Modes.gain == MODES_AUTO_GAIN) {
        UHD_INIT(uhd_usrp_set_rx_agc(Modes.usrp, true, channel),
            "Enabling UHD RX AGC");
    } else if (Modes.gain == MODES_MAX_GAIN) {
        UHD_INIT(uhd_usrp_set_normalized_rx_gain(Modes.usrp, 1.0, channel),
            "Setting maximum UHD RX gain");
    } else {
        UHD_INIT(uhd_usrp_set_rx_gain(
            Modes.usrp, Modes.gain / 10.0, channel, ""),
            "Setting UHD RX gain");
    }

    UHD_INIT(uhd_rx_streamer_make(&Modes.rx_streamer),
        "Creating UHD RX streamer");
    UHD_INIT(uhd_usrp_get_rx_stream(
        Modes.usrp, &stream_args, Modes.rx_streamer),
        "Configuring UHD RX streamer");
    UHD_INIT(uhd_rx_metadata_make(&Modes.rx_metadata),
        "Creating UHD RX metadata");

    UHD_INIT(uhd_usrp_get_rx_freq(Modes.usrp, channel, &actual_freq),
        "Reading UHD RX frequency");
    UHD_INIT(uhd_usrp_get_rx_gain(Modes.usrp, channel, "", &actual_gain),
        "Reading UHD RX gain");
    UHD_INIT(uhd_usrp_get_rx_bandwidth(
        Modes.usrp, channel, &actual_bandwidth), "Reading UHD RX bandwidth");
    UHD_INIT(uhd_usrp_get_rx_antenna(
        Modes.usrp, channel, actual_antenna, sizeof(actual_antenna)),
        "Reading UHD RX antenna");
    terminalPrint(stderr, TERM_CYAN,
        "UHD RX: channel=%zu antenna=%s rate=%.0f S/s frequency=%.0f Hz "
        "bandwidth=%.0f Hz gain=%.1f dB digital-scale=%u\n",
        channel, actual_antenna, actual_rate, actual_freq,
        actual_bandwidth, actual_gain, Modes.uhd_rx_scale);
    printUhdPort(channel, actual_antenna, 0);
    return 0;
}   //新增 USRP 初始化、2 MS/s 采样率校验、1090 MHz 调谐、增益/天线/带宽配置

static int modesInitUHDTX(void) {      //TX配置、streamer/metadata 与回读
    size_t channel = Modes.tx_channel;
    size_t channels[] = {channel};
    double actual_rate;
    double actual_freq;
    double actual_gain;
    double actual_bandwidth;
    char actual_antenna[128];
    uhd_tune_request_t tune_request = {
        .target_freq = Modes.tx_freq,
        .rf_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO,
        .rf_freq = 0,
        .dsp_freq_policy = UHD_TUNE_REQUEST_POLICY_AUTO,
        .dsp_freq = 0,
        .args = ""
    };
    uhd_tune_result_t tune_result;
    uhd_stream_args_t stream_args = {
        .cpu_format = "sc16",
        .otw_format = "sc16",
        .args = "",
        .channel_list = channels,
        .n_channels = 1
    };

    UHD_INIT(uhd_usrp_set_tx_rate(Modes.usrp, Modes.tx_rate, channel),
        "Setting UHD TX sample rate");
    UHD_INIT(uhd_usrp_set_tx_freq(
        Modes.usrp, &tune_request, channel, &tune_result),
        "Tuning UHD TX frequency");
    if (Modes.tx_bandwidth > 0) {
        UHD_INIT(uhd_usrp_set_tx_bandwidth(
            Modes.usrp, Modes.tx_bandwidth, channel),
            "Setting UHD TX bandwidth");
    }
    if (Modes.tx_antenna != NULL) {
        UHD_INIT(uhd_usrp_set_tx_antenna(
            Modes.usrp, Modes.tx_antenna, channel),
            "Setting UHD TX antenna");
    }
    UHD_INIT(uhd_usrp_set_tx_gain(
        Modes.usrp, Modes.tx_gain, channel, ""),
        "Setting UHD TX gain");

    UHD_INIT(uhd_tx_streamer_make(&Modes.tx_streamer),
        "Creating UHD TX streamer");
    UHD_INIT(uhd_usrp_get_tx_stream(
        Modes.usrp, &stream_args, Modes.tx_streamer),
        "Configuring UHD TX streamer");
    UHD_INIT(uhd_tx_metadata_make(
        &Modes.tx_metadata, false, 0, 0.0, false, false),
        "Creating UHD TX metadata");
    UHD_INIT(uhd_tx_metadata_make(
        &Modes.tx_sob_metadata, false, 0, 0.0, true, false),
        "Creating UHD TX start-of-burst metadata");
    UHD_INIT(uhd_tx_metadata_make(
        &Modes.tx_eob_metadata, false, 0, 0.0, false, true),
        "Creating UHD TX end-of-burst metadata");
    UHD_INIT(uhd_async_metadata_make(&Modes.tx_async_metadata),
        "Creating UHD TX async metadata");

    UHD_INIT(uhd_usrp_get_tx_rate(Modes.usrp, channel, &actual_rate),
        "Reading UHD TX sample rate");
    if (Modes.tx_console_enabled &&
        fabs(actual_rate - Modes.tx_rate) > Modes.tx_rate * 1e-4) {
        terminalPrint(stderr, TERM_RED, "[ERROR] UHD coerced interactive TX rate to %.0f S/s; "
            "requested %.0f S/s.\n", actual_rate, Modes.tx_rate);
        return -1;
    }
    UHD_INIT(uhd_usrp_get_tx_freq(Modes.usrp, channel, &actual_freq),
        "Reading UHD TX frequency");
    UHD_INIT(uhd_usrp_get_tx_gain(Modes.usrp, channel, "", &actual_gain),
        "Reading UHD TX gain");
    UHD_INIT(uhd_usrp_get_tx_bandwidth(
        Modes.usrp, channel, &actual_bandwidth), "Reading UHD TX bandwidth");
    UHD_INIT(uhd_usrp_get_tx_antenna(
        Modes.usrp, channel, actual_antenna, sizeof(actual_antenna)),
        "Reading UHD TX antenna");
    terminalPrint(stderr, TERM_CYAN,
        "UHD TX configured%s: channel=%zu "
        "antenna=%s rate=%.0f S/s frequency=%.0f Hz bandwidth=%.0f Hz "
        "gain=%.1f dB\n",
        Modes.tx_console_enabled ? " for interactive queue" :
        (Modes.tx_burst_samples ? " for finite burst" :
        " (configuration only)"),
        channel, actual_antenna, actual_rate, actual_freq, actual_bandwidth,
        actual_gain);
    printUhdPort(channel, actual_antenna, 1);
    return 0;
}

int modesInitUHD(void) {
    /* RX and TX share the device handle, but own separate streamers and
     * metadata. TX is configured only after an explicit --tx-enable.  单 USRP 句柄及显式启用控制 */
    UHD_INIT(uhd_usrp_make(&Modes.usrp, Modes.uhd_args),
        "Creating USRP");
    if (modesInitUHDRX() != 0) return -1;
    if (Modes.tx_enabled && modesInitUHDTX() != 0) return -1;
    if (Modes.tx_console_enabled)
        terminalPrint(stderr, TERM_CYAN,
            "Local RX verification requires the selected TX/RX port to feed "
            "the selected RX2 port through suitable attenuation; separate "
            "antennas do not guarantee a matching RX frame.\n");
    return 0;
}

static void reportUHDTXStats(const struct uhdTxStats *stats) {
    terminalPrint(stderr, TERM_GRAY,
        "UHD TX summary: requested-samples=%llu sent-samples=%llu "
        "partial-sends=%llu timeouts=%llu\n",
        (unsigned long long)stats->requested_samples,
        (unsigned long long)stats->sent_samples,
        (unsigned long long)stats->partial_sends,
        (unsigned long long)stats->timeouts);
}

static void reportUHDTXAsyncStats(const struct uhdTxStats *stats) {
    terminalPrint(stderr, TERM_GRAY,
        "UHD TX async summary: underflows=%llu sequence-errors=%llu "
        "time-errors=%llu burst-acks=%llu unknown-events=%llu "
        "async-errors=%llu\n",
        (unsigned long long)stats->underflows,
        (unsigned long long)stats->sequence_errors,
        (unsigned long long)stats->time_errors,
        (unsigned long long)stats->burst_acks,
        (unsigned long long)stats->unknown_events,
        (unsigned long long)stats->async_errors);
}

static void reportUHDTXError(const char *operation) {
    char message[512];

    uhd_get_last_error(message, sizeof(message));
    terminalPrint(stderr, TERM_RED, "[ERROR] %s failed: %s\n", operation, message);
}

static int txWorkerMaxNumSamps(void *context, size_t *max_samps) {
    uhd_error error;

    MODES_NOTUSED(context);
    error = uhd_tx_streamer_max_num_samps(Modes.tx_streamer, max_samps);
    if (error == UHD_ERROR_NONE) return 0;
    reportUHDTXError("Reading UHD TX maximum packet size");
    return -1;
}

static int txWorkerSend(void *context, const int16_t *samples, size_t count,
    enum txWorkerMetadataKind metadata_kind, double timeout, size_t *sent)
{
    const void *buffers[] = {samples};
    uhd_tx_metadata_handle *metadata = &Modes.tx_metadata;
    uhd_error error;

    MODES_NOTUSED(context);
    if (metadata_kind == TX_WORKER_METADATA_SOB)
        metadata = &Modes.tx_sob_metadata;
    else if (metadata_kind == TX_WORKER_METADATA_EOB)
        metadata = &Modes.tx_eob_metadata;
    error = uhd_tx_streamer_send(Modes.tx_streamer, buffers, count, metadata,
        timeout, sent);
    if (error == UHD_ERROR_NONE) return 0;
    reportUHDTXError(metadata_kind == TX_WORKER_METADATA_EOB
        ? "Sending UHD TX end-of-burst" : "Sending UHD TX samples");
    return -1;
}

static enum uhdTxAsyncReadResult txWorkerReadAsync(
    void *context, double timeout, struct uhdTxStats *stats)
{
    enum uhdTxAsyncReadResult result;

    MODES_NOTUSED(context);
    result = uhdTxReadAsyncEvent(Modes.tx_streamer,
        &Modes.tx_async_metadata, timeout, stats);
    if (result == UHD_TX_ASYNC_API_ERROR)
        reportUHDTXError("Reading UHD TX async metadata");
    return result;
}

static int txWorkerShutdownRequested(void *context) {
    MODES_NOTUSED(context);
    return shutdownRequested();
}

static double txWorkerMonotonicSeconds(void *context) {
    MODES_NOTUSED(context);
    return monotonicSeconds();
}

static void addTxStats(
    struct uhdTxStats *total, const struct uhdTxStats *task)
{
    total->requested_samples += task->requested_samples;
    total->sent_samples += task->sent_samples;
    total->partial_sends += task->partial_sends;
    total->timeouts += task->timeouts;
    total->underflows += task->underflows;
    total->sequence_errors += task->sequence_errors;
    total->time_errors += task->time_errors;
    total->burst_acks += task->burst_acks;
    total->unknown_events += task->unknown_events;
    total->async_errors += task->async_errors;
}

static int txTestStopRequested(void)
{
    int requested;
    pthread_mutex_lock(&rx_group_mutex);
    requested = RxConsole.test_stop_requested;
    pthread_mutex_unlock(&rx_group_mutex);
    return requested || shutdownRequested();
}

static void txTestWaitUntil(double deadline)
{
    while (!txTestStopRequested()) {
        double remaining = deadline - monotonicSeconds();
        struct timespec pause;
        if (remaining <= 0) break;
        if (remaining > 0.1) remaining = 0.1;
        pause.tv_sec = 0;
        pause.tv_nsec = (long)(remaining * 1000000000.0);
        nanosleep(&pause, NULL);
    }
}

/* This is the only thread allowed to reach uhd_tx_streamer_send().
 * It remains alive and serially consumes independent FIFO tasks. */
static void *txThreadEntryPoint(void *arg) {
    const struct txWorkerOps ops = {
        .context = NULL,
        .max_num_samps = txWorkerMaxNumSamps,
        .send = txWorkerSend,
        .read_async = txWorkerReadAsync,
        .shutdown_requested = txWorkerShutdownRequested,
        .monotonic_seconds = txWorkerMonotonicSeconds
    };
    struct txTask *task;

    MODES_NOTUSED(arg);
    memset(&Modes.tx_stats, 0, sizeof(Modes.tx_stats));
    modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_TX,
        MODES_THREAD_WAITING);

    while (txTaskQueuePop(&Modes.tx_queue, &task)) {
        const struct txWorkerConfig config = {
            .requested_samples = task->requested_samples,
            .source = task->source,
            .source_samples = task->source == TX_SOURCE_FILE
                ? task->iq.samples : NULL,
            .source_sample_count = task->source == TX_SOURCE_FILE
                ? task->iq.sample_count : 0,
            .send_timeout = MODES_TX_SEND_TIMEOUT,
            .max_consecutive_timeouts = MODES_TX_MAX_TIMEOUTS,
            .async_poll_timeout = MODES_TX_ASYNC_POLL_TIMEOUT,
            .async_drain_timeout = MODES_TX_ASYNC_DRAIN_TIMEOUT,
            .async_drain_seconds = MODES_TX_ASYNC_DRAIN_SECONDS
        };
        struct uhdTxStats task_stats;
        enum txWorkerResult result = TX_WORKER_OK;
        double test_started_at = 0;
        uint64_t burst_number = 0;

        modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_TX,
            MODES_THREAD_RUNNING);
        if (task->test_duration_seconds > 0) {
            test_started_at = monotonicSeconds();
            pthread_mutex_lock(&rx_group_mutex);
            RxConsole.test_started_at = test_started_at;
            RxConsole.test_last_report_at = test_started_at;
            pthread_mutex_unlock(&rx_group_mutex);
        }
        do {
            if (task->test_duration_seconds > 0 &&
                (txTestStopRequested() ||
                 monotonicSeconds() - test_started_at >= task->test_duration_seconds))
                break;
            burst_number++;
            if (task->test_duration_seconds > 0) {
                pthread_mutex_lock(&rx_group_mutex);
                RxConsole.test_bursts_started++;
                pthread_mutex_unlock(&rx_group_mutex);
            }
            if (task->test_duration_seconds > 0)
                terminalPrint(stdout, TERM_YELLOW,
                    "\n[TX test] task #%llu burst #%llu starting: %s samples=%llu\n",
                    (unsigned long long)task->id,
                    (unsigned long long)burst_number, task->description,
                    (unsigned long long)task->requested_samples);
            else
                terminalPrint(stderr, TERM_YELLOW,
                    "\n[TX] UHD TX task #%llu starting: %s samples=%llu%s%s\n",
                    (unsigned long long)task->id, task->description,
                    (unsigned long long)task->requested_samples,
                    task->iq_path[0] != '\0' ? " IQ=" : "",
                    task->iq_path);
            memset(&task_stats, 0, sizeof(task_stats));
            result = txWorkerRunFiniteBurst(&config, &ops, &task_stats);
            addTxStats(&Modes.tx_stats, &task_stats);
            Modes.tx_stats_valid = 1;
            if (task->test_duration_seconds > 0) {
                pthread_mutex_lock(&rx_group_mutex);
                RxConsole.test_sent_samples += task_stats.sent_samples;
                RxConsole.test_burst_acks += task_stats.burst_acks;
                if (result == TX_WORKER_OK)
                    RxConsole.test_bursts_completed++;
                pthread_mutex_unlock(&rx_group_mutex);
            }
            if (task->test_duration_seconds > 0)
                terminalPrint(stdout, result == TX_WORKER_ERROR ? TERM_RED : TERM_YELLOW,
                    "%s task #%llu burst #%llu complete: result=%s "
                    "sent-samples=%llu burst-acks=%llu timeouts=%llu "
                    "underflows=%llu\n",
                    result == TX_WORKER_ERROR ? "[TX error]" : "[TX test]",
                    (unsigned long long)task->id,
                    (unsigned long long)burst_number,
                    result == TX_WORKER_OK ? "ok" :
                    result == TX_WORKER_STOPPED ? "stopped" : "error",
                    (unsigned long long)task_stats.sent_samples,
                    (unsigned long long)task_stats.burst_acks,
                    (unsigned long long)task_stats.timeouts,
                    (unsigned long long)task_stats.underflows);
            else
                terminalPrint(stderr, result == TX_WORKER_ERROR ? TERM_RED : TERM_YELLOW,
                    "%s UHD TX task #%llu complete: result=%s\n",
                    result == TX_WORKER_ERROR ? "[TX error]" : "[TX]",
                    (unsigned long long)task->id,
                    result == TX_WORKER_OK ? "ok" :
                    result == TX_WORKER_STOPPED ? "stopped" : "error");
            if (task->test_duration_seconds == 0) {
                reportUHDTXStats(&task_stats);
                reportUHDTXAsyncStats(&task_stats);
            }
            if (result != TX_WORKER_OK || task->test_duration_seconds == 0)
                break;
            {
                double next_start = test_started_at +
                    burst_number * MODES_TX_TEST_INTERVAL_SECONDS;
                double deadline = test_started_at + task->test_duration_seconds;
                txTestWaitUntil(next_start < deadline ? next_start : deadline);
            }
        } while (1);
        Modes.tx_tasks_completed++;
        pthread_mutex_lock(&rx_group_mutex);
        if (task->test_duration_seconds > 0)
            RxConsole.test_finished_at = monotonicSeconds();
        rxGroupComplete(&RxConsole.group, task->id,
            result == TX_WORKER_OK && burst_number > 0,
            monotonicSeconds());
        pthread_mutex_unlock(&rx_group_mutex);
        if (task->test_duration_seconds > 0 && result == TX_WORKER_OK)
            terminalPrint(stdout, TERM_YELLOW,
                "[TX test] task #%llu ended; settling RX before the final report.\n",
                (unsigned long long)task->id);
        txTaskFree(task);

        if (result == TX_WORKER_ERROR) {
            Modes.uhd_tx_error = 1;
            modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_TX,
                MODES_THREAD_FAILED);
            requestShutdown(MODES_SHUTDOWN_TX_ERROR);
            return NULL;
        }
        if (result == TX_WORKER_STOPPED) break;
        modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_TX,
            MODES_THREAD_WAITING);
    }

    modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_TX,
        MODES_THREAD_STOPPED);
    return NULL;
}

static int submitInteractiveTx(void *context, struct txIqBuffer *iq,
    uint64_t id, const char *description, const char *iq_path,
    const uint8_t frames[ADSB_TX_MAX_FRAMES][ADSB_TX_FRAME_BYTES],
    size_t frame_count)
{
    int accepted;

    MODES_NOTUSED(context);
    pthread_mutex_lock(&rx_group_mutex);
    accepted = rxGroupStart(&RxConsole.group, id, frames, frame_count);
    if (accepted) {
        memset(RxConsole.have_sample, 0, sizeof(RxConsole.have_sample));
        RxConsole.other_valid_df17 = 0;
        RxConsole.iq_blocks = 0;
        RxConsole.rail_components = 0;
        RxConsole.peak_u8_offset = 0;
        RxConsole.valid_preambles_start = Modes.stat_valid_preamble;
        RxConsole.goodcrc_start = Modes.stat_goodcrc;
        RxConsole.test_mode = Modes.tx_test_duration > 0;
    }
    pthread_mutex_unlock(&rx_group_mutex);
    if (!accepted) return 0;

    accepted = txTaskQueuePushTimedFile(&Modes.tx_queue, id, iq,
        description, iq_path, Modes.tx_test_duration);
    if (!accepted) {
        pthread_mutex_lock(&rx_group_mutex);
        rxGroupReset(&RxConsole.group);
        pthread_mutex_unlock(&rx_group_mutex);
    }
    return accepted;
}

static void processInteractiveTxInput(void)
{
    enum interactiveTxInputResult result;

    if (!Modes.tx_console_initialized || !Modes.tx_console.started ||
        shutdownRequested()) return;
    result = interactiveTxPoll(&Modes.tx_console, submitInteractiveTx, NULL);
    if (result == INTERACTIVE_TX_STOP_REQUESTED)
        requestShutdown(MODES_SHUTDOWN_NORMAL);
    else if (result == INTERACTIVE_TX_TEST_STOP_REQUESTED) {
        int stopping = 0;
        pthread_mutex_lock(&rx_group_mutex);
        if (RxConsole.group.active && RxConsole.test_mode &&
            !RxConsole.group.tx_done) {
            RxConsole.test_stop_requested = 1;
            RxConsole.test_manual_stop = 1;
            stopping = 1;
        }
        pthread_mutex_unlock(&rx_group_mutex);
        terminalPrint(stdout, TERM_YELLOW, "%s\n",
            stopping ?
            "[TX test] Stop requested; finishing the current Burst." :
            "[TX test] Bursts have ended; preparing the final RX report.");
    }
    else if (result == INTERACTIVE_TX_INPUT_ERROR) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Interactive TX input failed; stopping.\n");
        requestShutdown(MODES_SHUTDOWN_TX_ERROR);
    }
}

/* We use a thread reading data in background, while the main thread
 * handles decoding and visualization of data to the user.
 *
 * The reading thread calls the RTLSDR API to read data asynchronously, and
 * uses a callback to populate the data buffer.
 * A Mutex is used to avoid races with the decoding thread. */
static int publishIQBlock(
    const unsigned char *buf, uint32_t len, int discontinuity)
{
    int dropped;

    pthread_mutex_lock(&Modes.data_mutex);
    if (len > MODES_DATA_LEN) len = MODES_DATA_LEN;
    dropped = Modes.data_ready;
    len &= ~1U;

    if (discontinuity) {
        memset(Modes.data, 127, MODES_OVERLAP_BYTES);
    } else {
        /* Keep enough samples to decode a message crossing two blocks. */
        memcpy(Modes.data, Modes.data+MODES_DATA_LEN, MODES_OVERLAP_BYTES);
    }
    memcpy(Modes.data+MODES_OVERLAP_BYTES, buf, len);
    if (len < MODES_DATA_LEN) {
        memset(Modes.data+MODES_OVERLAP_BYTES+len,
            127, MODES_DATA_LEN-len);
    }

    Modes.data_ready = 1;
    pthread_cond_signal(&Modes.data_cond);
    pthread_mutex_unlock(&Modes.data_mutex);
    return dropped;
}  //新增统一 publishIQBlock() 接口，RTL-SDR 和 UHD 都从这里向解码器提交数据,后续无论增加什么 SDR 设备，都不需要修改 ADS-B 解调算法，只需要实现对应的 IQ 输入适配。

void rtlsdrCallback(unsigned char *buf, uint32_t len, void *ctx) {
    MODES_NOTUSED(ctx);
    publishIQBlock(buf, len, 0);
}

void readDataFromUHD(void) {
    size_t max_samps;
    size_t items_recvd;
    size_t payload_used = 0;
    struct uhdRxStats stats = {0};
    int discontinuity = 1;
    int stream_started = 0;
    int16_t *samples = NULL;
    unsigned char *payload = NULL;
    uhd_stream_cmd_t start_cmd = {
        .stream_mode = UHD_STREAM_MODE_START_CONTINUOUS,
        .num_samps = 0,
        .stream_now = true,
        .time_spec_full_secs = 0,
        .time_spec_frac_secs = 0
    };
    uhd_stream_cmd_t stop_cmd = {
        .stream_mode = UHD_STREAM_MODE_STOP_CONTINUOUS,
        .num_samps = 0,
        .stream_now = true,
        .time_spec_full_secs = 0,
        .time_spec_frac_secs = 0
    };

    if (uhdCheck(uhd_rx_streamer_max_num_samps(
        Modes.rx_streamer, &max_samps),
        "Reading UHD maximum packet size") != 0) {
        Modes.uhd_reader_error = 1;
        goto rx_done;
    }

    samples = malloc(max_samps * 2 * sizeof(*samples));
    payload = malloc(MODES_DATA_LEN);
    if (samples == NULL || payload == NULL) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Out of memory allocating UHD RX buffers.\n");
        Modes.uhd_reader_error = 1;
        goto rx_done;
    }

    if (uhdCheck(uhd_rx_streamer_issue_stream_cmd(
        Modes.rx_streamer, &start_cmd),
        "Starting UHD RX stream") != 0) {
        Modes.uhd_reader_error = 1;
        goto rx_done;
    }
    stream_started = 1;
    stats.started_at = monotonicSeconds();
    stats.last_report_at = stats.started_at;

    while (!shutdownRequested()) {
        void *buffers[] = {samples};
        uhd_rx_metadata_error_code_t metadata_error;
        uhd_error error;
        size_t source_offset = 0;

        error = uhd_rx_streamer_recv(Modes.rx_streamer, buffers, max_samps,
            &Modes.rx_metadata, 1.0, false, &items_recvd);
        if (error != UHD_ERROR_NONE) {
            char message[512];
            uhd_get_last_error(message, sizeof(message));
            terminalPrint(stderr, TERM_RED, "[ERROR] UHD RX receive failed: %s\n", message);
            Modes.uhd_reader_error = 1;
            break;
        }

        if (uhdCheck(uhd_rx_metadata_error_code(
            Modes.rx_metadata, &metadata_error),
            "Reading UHD RX metadata") != 0) {
            Modes.uhd_reader_error = 1;
            break;
        }
        if (metadata_error == UHD_RX_METADATA_ERROR_CODE_TIMEOUT) {
            stats.timeouts++;
            maybeReportUHDStats(&stats);
            continue;
        }
        if (metadata_error == UHD_RX_METADATA_ERROR_CODE_OVERFLOW) {
            stats.overflows++;
            if (stats.overflows <= 10 || stats.overflows % 100 == 0) {
                terminalPrint(stderr, TERM_RED,
                    "[ERROR] UHD RX overflow (#%llu); discarding partial IQ block.\n",
                    (unsigned long long)stats.overflows);
            }
            payload_used = 0;
            discontinuity = 1;
            maybeReportUHDStats(&stats);
            continue;
        }
        if (metadata_error != UHD_RX_METADATA_ERROR_CODE_NONE) {
            char message[512];
            uhd_rx_metadata_strerror(
                Modes.rx_metadata, message, sizeof(message));
            terminalPrint(stderr, TERM_RED, "[ERROR] UHD RX metadata error: %s\n", message);
            Modes.uhd_reader_error = 1;
            break;
        }
        {
            size_t j;
            for (j = 0; j < items_recvd * 2; j++) {
                int32_t component = samples[j];
                int32_t magnitude = component < 0 ? -component : component;
                if (magnitude > stats.peak_component)
                    stats.peak_component = magnitude;
                if (component == -32768 || component == 32767)
                    stats.clipped_components++;
            }
        }
        stats.samples += items_recvd;

        while (source_offset < items_recvd) {
            size_t room = (MODES_DATA_LEN - payload_used) / 2;
            size_t take = items_recvd - source_offset;
            size_t j;

            if (take > room) take = room;
            for (j = 0; j < take; j++) {
                size_t src = (source_offset + j) * 2;
                size_t dst = payload_used + j * 2;
                payload[dst] = uhdRxSc16ToU8(
                    samples[src], Modes.uhd_rx_scale);
                payload[dst+1] = uhdRxSc16ToU8(
                    samples[src+1], Modes.uhd_rx_scale);
            }
            source_offset += take;
            payload_used += take * 2;

            if (payload_used == MODES_DATA_LEN) {
                stats.dropped_blocks += publishIQBlock(
                    payload, MODES_DATA_LEN, discontinuity);
                payload_used = 0;
                discontinuity = 0;
            }
        }
        maybeReportUHDStats(&stats);
    }

rx_done:
    if (stream_started && uhdCheck(uhd_rx_streamer_issue_stream_cmd(
        Modes.rx_streamer, &stop_cmd), "Stopping UHD RX stream") != 0)
        Modes.uhd_reader_error = 1;
    if (stats.started_at != 0) reportUHDStats(&stats, 1);
    Modes.rx_stats = stats;
    free(payload);
    free(samples);

    if (Modes.uhd_reader_error) requestShutdown(MODES_SHUTDOWN_RX_ERROR);
    wakeDecoder();
}     //新增 UHD RX streamer 接收循环，将 sc16 转换为原 dump1090 使用的交织 u8 IQ


/* This is used when --ifile is specified in order to read data from file
 * instead of using an RTLSDR device. */
void readDataFromFile(void) {
    pthread_mutex_lock(&Modes.data_mutex);
    while (!shutdownRequested()) {
        ssize_t nread, toread;
        unsigned char *p;

        if (Modes.data_ready) {
            pthread_cond_wait(&Modes.data_cond, &Modes.data_mutex);
            continue;
        }

        if (Modes.interactive) {
            pthread_mutex_unlock(&Modes.data_mutex);
            usleep(5000);
            pthread_mutex_lock(&Modes.data_mutex);
            if (shutdownRequested()) break;
        }

        /* Preserve the original overlap and EOF padding behavior. */
        memcpy(Modes.data, Modes.data + MODES_DATA_LEN, MODES_OVERLAP_BYTES);
        toread = MODES_DATA_LEN;
        p = Modes.data + MODES_OVERLAP_BYTES;
        while (toread) {
            nread = read(Modes.fd, p, toread);
            if (nread == 0 && Modes.filename != NULL &&
                Modes.fd != STDIN_FILENO && Modes.loop) {
                if (lseek(Modes.fd, 0, SEEK_SET) != -1) continue;
            }
            if (nread <= 0) {
                requestShutdown(MODES_SHUTDOWN_FILE_EOF);
                break;
            }
            p += nread;
            toread -= nread;
        }
        if (toread) memset(p, 127, toread);
        Modes.data_ready = 1;
        pthread_cond_signal(&Modes.data_cond);
        if (shutdownRequested()) break;
    }
    pthread_mutex_unlock(&Modes.data_mutex);
}

/* We read data using a thread, so the main thread only handles decoding
 * without caring about data acquisition. */
void *readerThreadEntryPoint(void *arg) {
    MODES_NOTUSED(arg);
    modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_RX,
        MODES_THREAD_RUNNING);

    if (Modes.filename != NULL) {
        readDataFromFile();
    } else if (Modes.input_type == MODES_INPUT_UHD) {
        readDataFromUHD();
    } else {
        int error = rtlsdr_read_async(Modes.dev, rtlsdrCallback, NULL,
            MODES_ASYNC_BUF_NUMBER, MODES_DATA_LEN);
        if (!shutdownRequested()) {
            terminalPrint(stderr, TERM_RED, "[ERROR] RTL-SDR receive stopped unexpectedly: %d\n", error);
            Modes.uhd_reader_error = 1;
            requestShutdown(MODES_SHUTDOWN_RX_ERROR);
        }
    }

    modesLifecycleSetThreadStatus(&Modes.lifecycle, MODES_THREAD_RX,
        Modes.uhd_reader_error ? MODES_THREAD_FAILED : MODES_THREAD_STOPPED);
    wakeDecoder();
    return NULL;
}

/* ============================== Debugging ================================= */

/* Helper function for dumpMagnitudeVector().
 * It prints a single bar used to display raw signals.
 *
 * Since every magnitude sample is between 0-255, the function uses
 * up to 63 characters for every bar. Every character represents
 * a length of 4, 3, 2, 1, specifically:
 *
 * "O" is 4
 * "o" is 3
 * "-" is 2
 * "." is 1
 */
void dumpMagnitudeBar(int index, int magnitude) {
    char *set = " .-o";
    char buf[256];
    int div = magnitude / 256 / 4;
    int rem = magnitude / 256 % 4;

    memset(buf,'O',div);
    buf[div] = set[rem];
    buf[div+1] = '\0';

    if (index >= 0) {
        int markchar = ']';

        /* preamble peaks are marked with ">" */
        if (index == 0 || index == 2 || index == 7 || index == 9)
            markchar = '>';
        /* Data peaks are marked to distinguish pairs of bits. */
        if (index >= 16) markchar = ((index-16)/2 & 1) ? '|' : ')';
        printf("[%.3d%c |%-66s %d\n", index, markchar, buf, magnitude);
    } else {
        printf("[%.2d] |%-66s %d\n", index, buf, magnitude);
    }
}

/* Display an ASCII-art alike graphical representation of the undecoded
 * message as a magnitude signal.
 *
 * The message starts at the specified offset in the "m" buffer.
 * The function will display enough data to cover a short 56 bit message.
 *
 * If possible a few samples before the start of the messsage are included
 * for context. */

void dumpMagnitudeVector(uint16_t *m, uint32_t offset) {
    uint32_t padding = 5; /* Show a few samples before the actual start. */
    uint32_t start = (offset < padding) ? 0 : offset-padding;
    uint32_t end = offset + (MODES_PREAMBLE_US*2)+(MODES_SHORT_MSG_BITS*2) - 1;
    uint32_t j;

    for (j = start; j <= end; j++) {
        dumpMagnitudeBar(j-offset, m[j]);
    }
}

/* Produce a raw representation of the message as a Javascript file
 * loadable by debug.html. */
void dumpRawMessageJS(char *descr, unsigned char *msg,
                      uint16_t *m, uint32_t offset, int fixable)
{
    int padding = 5; /* Show a few samples before the actual start. */
    int start = offset - padding;
    int end = offset + (MODES_PREAMBLE_US*2)+(MODES_LONG_MSG_BITS*2) - 1;
    FILE *fp;
    int j, fix1 = -1, fix2 = -1;

    if (fixable != -1) {
        fix1 = fixable & 0xff;
        if (fixable > 255) fix2 = fixable >> 8;
    }

    if ((fp = fopen("frames.js","a")) == NULL) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Error opening frames.js: %s\n", strerror(errno));
        exit(1);
    }

    fprintf(fp,"frames.push({\"descr\": \"%s\", \"mag\": [", descr);
    for (j = start; j <= end; j++) {
        fprintf(fp,"%d", j < 0 ? 0 : m[j]);
        if (j != end) fprintf(fp,",");
    }
    fprintf(fp,"], \"fix1\": %d, \"fix2\": %d, \"bits\": %d, \"hex\": \"",
        fix1, fix2, modesMessageLenByType(msg[0]>>3));
    for (j = 0; j < MODES_LONG_MSG_BYTES; j++)
        fprintf(fp,"\\x%02x",msg[j]);
    fprintf(fp,"\"});\n");
    fclose(fp);
}

/* This is a wrapper for dumpMagnitudeVector() that also show the message
 * in hex format with an additional description.
 *
 * descr  is the additional message to show to describe the dump.
 * msg    points to the decoded message
 * m      is the original magnitude vector
 * offset is the offset where the message starts
 *
 * The function also produces the Javascript file used by debug.html to
 * display packets in a graphical format if the Javascript output was
 * enabled.
 */
void dumpRawMessage(char *descr, unsigned char *msg,
                    uint16_t *m, uint32_t offset)
{
    int j;
    int msgtype = msg[0]>>3;
    int fixable = -1;

    if (msgtype == 11 || msgtype == 17 || msgtype == 18) {
        int msgbits = (msgtype == 11) ? MODES_SHORT_MSG_BITS :
                                        MODES_LONG_MSG_BITS;
        unsigned char aux[MODES_LONG_MSG_BYTES];
        memcpy(aux, msg, msgbits/8);
        fixable = fixBitErrors(aux, msgbits, MODES_MAX_BITERRORS, NULL);
    }

    if (Modes.debug & MODES_DEBUG_JS) {
        dumpRawMessageJS(descr, msg, m, offset, fixable);
        return;
    }

    printf("\n--- %s\n    ", descr);
    for (j = 0; j < MODES_LONG_MSG_BYTES; j++) {
        printf("%02x",msg[j]);
        if (j == MODES_SHORT_MSG_BYTES-1) printf(" ... ");
    }
    printf(" (DF %d, Fixable: %d)\n", msgtype, fixable);
    dumpMagnitudeVector(m,offset);
    printf("---\n\n");
}

/* ===================== Mode S detection and decoding  ===================== */

/* Parity table for MODE S Messages.
 * The table contains 112 elements, every element corresponds to a bit set
 * in the message, starting from the first bit of actual data after the
 * preamble.
 *
 * For messages of 112 bit, the whole table is used.
 * For messages of 56 bits only the last 56 elements are used.
 *
 * The algorithm is as simple as xoring all the elements in this table
 * for which the corresponding bit on the message is set to 1.
 *
 * The latest 24 elements in this table are set to 0 as the checksum at the
 * end of the message should not affect the computation.
 *
 * Note: this function can be used with DF11 and DF17, other modes have
 * the CRC xored with the sender address as they are reply to interrogations,
 * but a casual listener can't split the address from the checksum.
 */
uint32_t modes_checksum_table[112] = {
0x3935ea, 0x1c9af5, 0xf1b77e, 0x78dbbf, 0xc397db, 0x9e31e9, 0xb0e2f0, 0x587178,
0x2c38bc, 0x161c5e, 0x0b0e2f, 0xfa7d13, 0x82c48d, 0xbe9842, 0x5f4c21, 0xd05c14,
0x682e0a, 0x341705, 0xe5f186, 0x72f8c3, 0xc68665, 0x9cb936, 0x4e5c9b, 0xd8d449,
0x939020, 0x49c810, 0x24e408, 0x127204, 0x093902, 0x049c81, 0xfdb444, 0x7eda22,
0x3f6d11, 0xe04c8c, 0x702646, 0x381323, 0xe3f395, 0x8e03ce, 0x4701e7, 0xdc7af7,
0x91c77f, 0xb719bb, 0xa476d9, 0xadc168, 0x56e0b4, 0x2b705a, 0x15b82d, 0xf52612,
0x7a9309, 0xc2b380, 0x6159c0, 0x30ace0, 0x185670, 0x0c2b38, 0x06159c, 0x030ace,
0x018567, 0xff38b7, 0x80665f, 0xbfc92b, 0xa01e91, 0xaff54c, 0x57faa6, 0x2bfd53,
0xea04ad, 0x8af852, 0x457c29, 0xdd4410, 0x6ea208, 0x375104, 0x1ba882, 0x0dd441,
0xf91024, 0x7c8812, 0x3e4409, 0xe0d800, 0x706c00, 0x383600, 0x1c1b00, 0x0e0d80,
0x0706c0, 0x038360, 0x01c1b0, 0x00e0d8, 0x00706c, 0x003836, 0x001c1b, 0xfff409,
0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000,
0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000,
0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000, 0x000000
};

/* Compute the CRC of a Mode S message (data portion only).
 * This returns just the CRC computed from the data bits, without XORing
 * with the transmitted CRC/AP field. Used by bruteForceAP. */
uint32_t modesComputeCRC(unsigned char *msg, int bits) {
    uint32_t crc = 0;
    int offset = (bits == 112) ? 0 : (112-56);
    int j;

    /* Compute CRC of data portion (exclude last 24 CRC bits). */
    for(j = 0; j < bits - 24; j++) {
        int byte = j/8;
        int bit = j%8;
        int bitmask = 1 << (7-bit);

        /* If bit is set, xor with corresponding table entry. */
        if (msg[byte] & bitmask)
            crc ^= modes_checksum_table[j+offset];
    }
    return crc & 0x00FFFFFF;
}

/* Compute the CRC syndrome of a Mode S message.
 *
 * This function computes the CRC of the data portion (excluding the last
 * 24 bits which are the transmitted CRC), then XORs with the transmitted
 * CRC. The result is the "syndrome":
 *
 *   - For a valid message: syndrome = 0
 *   - For a corrupted message: syndrome = XOR of table entries for flipped bits
 *
 * This property makes syndrome-based error correction possible: we can
 * precompute syndromes for all possible single/double bit errors and look
 * them up in a table. */
uint32_t modesChecksum(unsigned char *msg, int bits) {
    uint32_t crc = modesComputeCRC(msg, bits);
    uint32_t rem;

    /* XOR with the transmitted CRC (last 3 bytes) to get the syndrome. */
    rem = ((uint32_t)msg[(bits/8)-3] << 16) |
          ((uint32_t)msg[(bits/8)-2] << 8) |
           (uint32_t)msg[(bits/8)-1];
    return (crc ^ rem) & 0x00FFFFFF; /* 24 bit syndrome. */
}

/* Given the Downlink Format (DF) of the message, return the message length
 * in bits. */
int modesMessageLenByType(int type) {
    if (type == 16 || type == 17 ||
        type == 18 || type == 19 ||
        type == 20 || type == 21)
        return MODES_LONG_MSG_BITS;
    else
        return MODES_SHORT_MSG_BITS;
}

/* Comparison function for qsort/bsearch on errorinfo by syndrome. */
int cmpErrorInfo(const void *a, const void *b) {
    const struct errorinfo *ea = (const struct errorinfo *)a;
    const struct errorinfo *eb = (const struct errorinfo *)b;
    if (ea->syndrome < eb->syndrome) return -1;
    if (ea->syndrome > eb->syndrome) return 1;
    return 0;
}

/* ===================== Error correction via syndrome table ================
 *
 * What is a syndrome?
 * -------------------
 * In CRC-based error detection, a "syndrome" is the CRC computed on a
 * received message. For a valid message, the syndrome is zero (or matches
 * the expected CRC). When bits get corrupted during transmission, the
 * syndrome becomes non-zero.
 *
 * The key insight is that the syndrome depends ONLY on which bits were
 * flipped, not on the message content itself. If we flip bit X in any
 * Mode S message, we always get the same syndrome value S_x. This property
 * comes from the linearity of CRC (it's based on polynomial arithmetic
 * over GF(2) - basically XOR operations).
 *
 * For two-bit errors, flipping bits X and Y produces syndrome S_x XOR S_y.
 *
 * So we can precompute a lookup table:
 *   - For each single bit position X, compute S_x
 *   - For each pair of bit positions X,Y, compute S_x XOR S_y
 *
 * When we receive a message with a non-zero syndrome S, we search the table
 * for S. If found, we know exactly which bit(s) to flip to fix the message.
 *
 * This turns O(n) or O(n^2) brute force error correction into O(log n)
 * binary search, making it much faster for real-time decoding.
 * ========================================================================= */

/* Compute the table of all syndromes for 1-bit and 2-bit error vectors.
 * We don't include the first 5 bits (the DF type field) since corrupting
 * those would change the message type and length, making correction risky. */
void modesInitErrorInfo(void) {
    unsigned char msg[MODES_LONG_MSG_BYTES];
    int i, j, n;
    uint32_t crc;

    n = 0;
    memset(bitErrorTable, 0, sizeof(bitErrorTable));
    memset(msg, 0, MODES_LONG_MSG_BYTES);

    /* Add all possible single and double bit errors.
     * Don't include errors in first 5 bits (DF type). */
    for (i = 5; i < MODES_LONG_MSG_BITS; i++) {
        int bytepos0 = (i >> 3);
        int mask0 = 1 << (7 - (i & 7));
        msg[bytepos0] ^= mask0;  /* Create error at bit i. */
        crc = modesChecksum(msg, MODES_LONG_MSG_BITS);

        /* Single bit error case. */
        bitErrorTable[n].syndrome = crc;
        bitErrorTable[n].bits = 1;
        bitErrorTable[n].pos[0] = i;
        bitErrorTable[n].pos[1] = -1;
        n++;

        /* Two-bit error cases. */
        for (j = i + 1; j < MODES_LONG_MSG_BITS; j++) {
            int bytepos1 = (j >> 3);
            int mask1 = 1 << (7 - (j & 7));
            msg[bytepos1] ^= mask1;  /* Create error at bit j. */
            crc = modesChecksum(msg, MODES_LONG_MSG_BITS);

            if (n >= NERRORINFO) break;

            bitErrorTable[n].syndrome = crc;
            bitErrorTable[n].bits = 2;
            bitErrorTable[n].pos[0] = i;
            bitErrorTable[n].pos[1] = j;
            n++;

            msg[bytepos1] ^= mask1;  /* Revert error at bit j. */
        }
        msg[bytepos0] ^= mask0;  /* Revert error at bit i. */
    }

    /* Sort by syndrome for binary search. */
    qsort(bitErrorTable, NERRORINFO, sizeof(struct errorinfo), cmpErrorInfo);
}

/* Given a received message, compute its syndrome and look it up in the
 * precomputed table. If we find a match, we know the exact bit positions
 * that were corrupted during transmission, and we can flip them back.
 *
 * The 'maxfix' parameter limits how many bits we're willing to correct:
 * fixing 1 bit is quite safe, but 2-bit correction has a higher chance
 * of "fixing" a random message into a valid but wrong one (birthday paradox).
 *
 * Returns the number of bits corrected (0 if syndrome not found or would
 * require too many bit fixes). If 'fixedbits' is not NULL, stores the
 * corrected bit positions there. */
int fixBitErrors(unsigned char *msg, int bits, int maxfix, int *fixedbits) {
    struct errorinfo *pei;
    struct errorinfo ei;
    int bitpos, offset, i, res;

    memset(&ei, 0, sizeof(struct errorinfo));
    ei.syndrome = modesChecksum(msg, bits);

    pei = bsearch(&ei, bitErrorTable, NERRORINFO,
                  sizeof(struct errorinfo), cmpErrorInfo);
    if (pei == NULL) {
        return 0;  /* No matching syndrome found. */
    }

    /* Check if syndrome fixes more bits than allowed. */
    if (pei->bits > maxfix) {
        return 0;
    }

    /* Check that all bit positions lie inside the message length. */
    offset = MODES_LONG_MSG_BITS - bits;
    for (i = 0; i < pei->bits; i++) {
        bitpos = pei->pos[i] - offset;
        if ((bitpos < 0) || (bitpos >= bits)) {
            return 0;
        }
    }

    /* Fix the bits. */
    res = 0;
    for (i = 0; i < pei->bits; i++) {
        bitpos = pei->pos[i] - offset;
        msg[bitpos >> 3] ^= (1 << (7 - (bitpos & 7)));
        if (fixedbits) {
            fixedbits[res++] = bitpos;
        } else {
            res++;
        }
    }
    return res;
}

/* Hash the ICAO address to index our cache of MODES_ICAO_CACHE_LEN
 * elements, that is assumed to be a power of two. */
uint32_t ICAOCacheHashAddress(uint32_t a) {
    /* The following three rounds wil make sure that every bit affects
     * every output bit with ~ 50% of probability. */
    a = ((a >> 16) ^ a) * 0x45d9f3b;
    a = ((a >> 16) ^ a) * 0x45d9f3b;
    a = ((a >> 16) ^ a);
    return a & (MODES_ICAO_CACHE_LEN-1);
}

/* Add the specified entry to the cache of recently seen ICAO addresses.
 * Note that we also add a timestamp so that we can make sure that the
 * entry is only valid for MODES_ICAO_CACHE_TTL seconds. */
void addRecentlySeenICAOAddr(uint32_t addr) {
    uint32_t h = ICAOCacheHashAddress(addr);
    Modes.icao_cache[h*2] = addr;
    Modes.icao_cache[h*2+1] = (uint32_t) time(NULL);
}

/* Returns 1 if the specified ICAO address was seen in a DF format with
 * proper checksum (not xored with address) no more than * MODES_ICAO_CACHE_TTL
 * seconds ago. Otherwise returns 0. */
int ICAOAddressWasRecentlySeen(uint32_t addr) {
    uint32_t h = ICAOCacheHashAddress(addr);
    uint32_t a = Modes.icao_cache[h*2];
    uint32_t t = Modes.icao_cache[h*2+1];

    return a && a == addr && time(NULL)-t <= MODES_ICAO_CACHE_TTL;
}

/* If the message type has the checksum xored with the ICAO address, try to
 * brute force it using a list of recently seen ICAO addresses.
 *
 * Do this in a brute-force fashion by xoring the predicted CRC with
 * the address XOR checksum field in the message. This will recover the
 * address: if we found it in our cache, we can assume the message is ok.
 *
 * This function expects mm->msgtype and mm->msgbits to be correctly
 * populated by the caller.
 *
 * On success the correct ICAO address is stored in the modesMessage
 * structure in the aa3, aa2, and aa1 fiedls.
 *
 * If the function successfully recovers a message with a correct checksum
 * it returns 1. Otherwise 0 is returned. */
int bruteForceAP(unsigned char *msg, struct modesMessage *mm) {
    unsigned char aux[MODES_LONG_MSG_BYTES];
    int msgtype = mm->msgtype;
    int msgbits = mm->msgbits;

    if (msgtype == 0 ||         /* Short air surveillance */
        msgtype == 4 ||         /* Surveillance, altitude reply */
        msgtype == 5 ||         /* Surveillance, identity reply */
        msgtype == 16 ||        /* Long Air-Air survillance */
        msgtype == 20 ||        /* Comm-A, altitude request */
        msgtype == 21 ||        /* Comm-A, identity request */
        msgtype == 24)          /* Comm-C ELM */
    {
        uint32_t addr;
        uint32_t crc;
        int lastbyte = (msgbits/8)-1;

        /* Work on a copy. */
        memcpy(aux,msg,msgbits/8);

        /* Compute the CRC of the message and XOR it with the AP field
         * so that we recover the address, because:
         *
         * (ADDR xor CRC) xor CRC = ADDR.
         * We use modesComputeCRC (not modesChecksum) to get just the CRC. */
        crc = modesComputeCRC(aux,msgbits);
        aux[lastbyte] ^= crc & 0xff;
        aux[lastbyte-1] ^= (crc >> 8) & 0xff;
        aux[lastbyte-2] ^= (crc >> 16) & 0xff;
        
        /* If the obtained address exists in our cache we consider
         * the message valid. */
        addr = aux[lastbyte] | (aux[lastbyte-1] << 8) | (aux[lastbyte-2] << 16);
        if (ICAOAddressWasRecentlySeen(addr)) {
            mm->aa1 = aux[lastbyte-2];
            mm->aa2 = aux[lastbyte-1];
            mm->aa3 = aux[lastbyte];
            return 1;
        }
    }
    return 0;
}

/* Decode the 13 bit AC altitude field (in DF 20 and others).
 * Returns the altitude, and set 'unit' to either MODES_UNIT_METERS
 * or MDOES_UNIT_FEETS. */
int decodeAC13Field(unsigned char *msg, int *unit) {
    int m_bit = msg[3] & (1<<6);
    int q_bit = msg[3] & (1<<4);

    if (!m_bit) {
        *unit = MODES_UNIT_FEET;
        if (q_bit) {
            /* N is the 11 bit integer resulting from the removal of bit
             * Q and M */
            int n = ((msg[2]&31)<<6) |
                    ((msg[3]&0x80)>>2) |
                    ((msg[3]&0x20)>>1) |
                     (msg[3]&15);
            /* The final altitude is due to the resulting number multiplied
             * by 25, minus 1000. */
            return n*25-1000;
        } else {
            /* TODO: Implement altitude where Q=0 and M=0 */
        }
    } else {
        *unit = MODES_UNIT_METERS;
        /* TODO: Implement altitude when meter unit is selected. */
    }
    return 0;
}

/* Decode the 12 bit AC altitude field (in DF 17 and others).
 * Returns the altitude or 0 if it can't be decoded. */
int decodeAC12Field(unsigned char *msg, int *unit) {
    int q_bit = msg[5] & 1;

    if (q_bit) {
        /* N is the 11 bit integer resulting from the removal of bit
         * Q */
        *unit = MODES_UNIT_FEET;
        int n = ((msg[5]>>1)<<4) | ((msg[6]&0xF0) >> 4);
        /* The final altitude is due to the resulting number multiplied
         * by 25, minus 1000. */
        return n*25-1000;
    } else {
        return 0;
    }
}

/* Capability table. */
char *ca_str[8] = {
    /* 0 */ "Level 1 (Survillance Only)",
    /* 1 */ "Level 2 (DF0,4,5,11)",
    /* 2 */ "Level 3 (DF0,4,5,11,20,21)",
    /* 3 */ "Level 4 (DF0,4,5,11,20,21,24)",
    /* 4 */ "Level 2+3+4 (DF0,4,5,11,20,21,24,code7 - is on ground)",
    /* 5 */ "Level 2+3+4 (DF0,4,5,11,20,21,24,code7 - is on airborne)",
    /* 6 */ "Level 2+3+4 (DF0,4,5,11,20,21,24,code7)",
    /* 7 */ "Level 7 ???"
};

/* Flight status table. */
char *fs_str[8] = {
    /* 0 */ "Normal, Airborne",
    /* 1 */ "Normal, On the ground",
    /* 2 */ "ALERT,  Airborne",
    /* 3 */ "ALERT,  On the ground",
    /* 4 */ "ALERT & Special Position Identification. Airborne or Ground",
    /* 5 */ "Special Position Identification. Airborne or Ground",
    /* 6 */ "Value 6 is not assigned",
    /* 7 */ "Value 7 is not assigned"
};

/* ME message type to description table. */
char *me_str[] = {
};

char *getMEDescription(int metype, int mesub) {
    char *mename = "Unknown";

    if (metype >= 1 && metype <= 4)
        mename = "Aircraft Identification and Category";
    else if (metype >= 5 && metype <= 8)
        mename = "Surface Position";
    else if (metype >= 9 && metype <= 18)
        mename = "Airborne Position (Baro Altitude)";
    else if (metype == 19 && mesub >=1 && mesub <= 4)
        mename = "Airborne Velocity";
    else if (metype >= 20 && metype <= 22)
        mename = "Airborne Position (GNSS Height)";
    else if (metype == 23 && mesub == 0)
        mename = "Test Message";
    else if (metype == 24 && mesub == 1)
        mename = "Surface System Status";
    else if (metype == 28 && mesub == 1)
        mename = "Extended Squitter Aircraft Status (Emergency)";
    else if (metype == 28 && mesub == 2)
        mename = "Extended Squitter Aircraft Status (1090ES TCAS RA)";
    else if (metype == 29 && (mesub == 0 || mesub == 1))
        mename = "Target State and Status Message";
    else if (metype == 31 && (mesub == 0 || mesub == 1))
        mename = "Aircraft Operational Status Message";
    return mename;
}

/* Decode a raw Mode S message demodulated as a stream of bytes by
 * detectModeS(), and split it into fields populating a modesMessage
 * structure. */
void decodeModesMessage(struct modesMessage *mm, unsigned char *msg) {
    char *ais_charset = "?ABCDEFGHIJKLMNOPQRSTUVWXYZ????? ???????????????0123456789??????";

    mm->position_valid = 0;
    /* Work on our local copy */
    memcpy(mm->msg,msg,MODES_LONG_MSG_BYTES);
    msg = mm->msg;

    /* Get the message type ASAP as other operations depend on this */
    mm->msgtype = msg[0]>>3;    /* Downlink Format */
    mm->msgbits = modesMessageLenByType(mm->msgtype);

    /* Compute the syndrome (CRC XOR transmitted CRC).
     * For a valid message, syndrome = 0. */
    mm->crc = modesChecksum(msg, mm->msgbits);

    /* Check CRC (syndrome == 0 means valid) and fix bit errors using
     * the CRC when possible (DF 11, 17, 18). Use fast table-based lookup. */
    mm->errorbit = -1;  /* No error */
    mm->iid = 0;        /* Interrogator Identifier (used by DF 11) */
    mm->crcok = (mm->crc == 0);

    if (!mm->crcok && Modes.fix_errors &&
        (mm->msgtype == 11 || mm->msgtype == 17 || mm->msgtype == 18))
    {
        int maxfix = Modes.aggressive ? MODES_MAX_BITERRORS : 1;
        int fixedbits[MODES_MAX_BITERRORS];
        int nfixed = fixBitErrors(msg, mm->msgbits, maxfix, fixedbits);
        if (nfixed > 0) {
            mm->crc = modesChecksum(msg, mm->msgbits);
            mm->crcok = (mm->crc == 0);
            mm->errorbit = fixedbits[0];
            if (nfixed == 1) {
                Modes.stat_single_bit_fix++;
            } else {
                Modes.stat_two_bits_fix++;
            }
        }
    }

    /* Note that most of the other computation happens *after* we fix
     * the single bit errors, otherwise we would need to recompute the
     * fields again. */
    mm->ca = msg[0] & 7;        /* Responder capabilities. */

    /* ICAO address */
    mm->aa1 = msg[1];
    mm->aa2 = msg[2];
    mm->aa3 = msg[3];

    /* DF 17 type (assuming this is a DF17, otherwise not used) */
    mm->metype = msg[4] >> 3;   /* Extended squitter message type. */
    mm->mesub = msg[4] & 7;     /* Extended squitter message subtype. */

    /* Fields for DF4,5,20,21 */
    mm->fs = msg[0] & 7;        /* Flight status for DF4,5,20,21 */
    mm->dr = msg[1] >> 3 & 31;  /* Request extraction of downlink request. */
    mm->um = ((msg[1] & 7)<<3)| /* Request extraction of downlink request. */
              msg[2]>>5;

    /* In the squawk (identity) field bits are interleaved like that
     * (message bit 20 to bit 32):
     *
     * C1-A1-C2-A2-C4-A4-ZERO-B1-D1-B2-D2-B4-D4
     *
     * So every group of three bits A, B, C, D represent an integer
     * from 0 to 7.
     *
     * The actual meaning is just 4 octal numbers, but we convert it
     * into a base ten number tha happens to represent the four
     * octal numbers.
     *
     * For more info: http://en.wikipedia.org/wiki/Gillham_code */
    {
        int a,b,c,d;

        a = ((msg[3] & 0x80) >> 5) |
            ((msg[2] & 0x02) >> 0) |
            ((msg[2] & 0x08) >> 3);
        b = ((msg[3] & 0x02) << 1) |
            ((msg[3] & 0x08) >> 2) |
            ((msg[3] & 0x20) >> 5);
        c = ((msg[2] & 0x01) << 2) |
            ((msg[2] & 0x04) >> 1) |
            ((msg[2] & 0x10) >> 4);
        d = ((msg[3] & 0x01) << 2) |
            ((msg[3] & 0x04) >> 1) |
            ((msg[3] & 0x10) >> 4);
        mm->identity = a*1000 + b*100 + c*10 + d;
    }

    /* DF 11, 17 & 18: try to populate our ICAO addresses whitelist.
     * DFs with an AP field (xored addr and crc), try to decode it. */
    if (mm->msgtype != 11 && mm->msgtype != 17 && mm->msgtype != 18) {
        /* Check if we can check the checksum for the Downlink Formats where
         * the checksum is xored with the aircraft ICAO address. We try to
         * brute force it using a list of recently seen aircraft addresses. */
        if (bruteForceAP(msg,mm)) {
            /* We recovered the message, mark the checksum as valid. */
            mm->crcok = 1;
        } else {
            mm->crcok = 0;
        }
    } else {
        /* If this is DF 11, 17 or 18 and the checksum was ok,
         * we can add this address to the list of recently seen
         * addresses. */
        uint32_t addr = (mm->aa1 << 16) | (mm->aa2 << 8) | mm->aa3;
        if (mm->crcok && mm->errorbit == -1) {
            addRecentlySeenICAOAddr(addr);
        }

        /* DF 11: For messages with small CRC residual (<80), treat as
         * valid IID (Interrogator Identifier) if ICAO is known. */
        if (mm->msgtype == 11 && !mm->crcok && mm->crc < 80) {
            if (ICAOAddressWasRecentlySeen(addr)) {
                mm->iid = mm->crc;
                mm->crcok = 1;
            }
        }
    }

    /* Decode 13 bit altitude for DF0, DF4, DF16, DF20 */
    if (mm->msgtype == 0 || mm->msgtype == 4 ||
        mm->msgtype == 16 || mm->msgtype == 20) {
        mm->altitude = decodeAC13Field(msg, &mm->unit);
    }

    /* Decode extended squitter specific stuff.
     * DF 17 = ADS-B from transponder, DF 18 = ADS-B from non-transponder.
     * Both use the same extended squitter format. */
    if (mm->msgtype == 17 || mm->msgtype == 18) {
        /* Decode the extended squitter message. */

        if (mm->metype >= 1 && mm->metype <= 4) {
            /* Aircraft Identification and Category */
            mm->aircraft_type = mm->metype-1;
            mm->flight[0] = ais_charset[msg[5]>>2];
            mm->flight[1] = ais_charset[((msg[5]&3)<<4)|(msg[6]>>4)];
            mm->flight[2] = ais_charset[((msg[6]&15)<<2)|(msg[7]>>6)];
            mm->flight[3] = ais_charset[msg[7]&63];
            mm->flight[4] = ais_charset[msg[8]>>2];
            mm->flight[5] = ais_charset[((msg[8]&3)<<4)|(msg[9]>>4)];
            mm->flight[6] = ais_charset[((msg[9]&15)<<2)|(msg[10]>>6)];
            mm->flight[7] = ais_charset[msg[10]&63];
            mm->flight[8] = '\0';
        } else if (mm->metype >= 5 && mm->metype <= 8) {
            /* Surface position Message.
             *
             * The message format is:
             * - Type code (TC): 5 bits (value 5-8)
             * - Movement: 7 bits (encoded ground speed)
             * - Ground track status: 1 bit (1 = valid)
             * - Ground track: 7 bits (0-127 -> 0-360 degrees)
             * - Time flag: 1 bit
             * - CPR format: 1 bit (0 = even, 1 = odd)
             * - CPR latitude: 17 bits
             * - CPR longitude: 17 bits */
            mm->movement = ((msg[4] & 0x07) << 4) | (msg[5] >> 4);
            mm->movement_valid = (mm->movement != 0);
            mm->ground_track_valid = (msg[5] >> 3) & 1;
            mm->ground_track = ((msg[5] & 0x07) << 4) | (msg[6] >> 4);
            mm->ground_track = mm->ground_track * 360 / 128;
            mm->fflag = (msg[6] >> 2) & 1;
            mm->tflag = (msg[6] >> 3) & 1;
            mm->raw_latitude = ((msg[6] & 3) << 15) |
                                (msg[7] << 7) |
                                (msg[8] >> 1);
            mm->raw_longitude = ((msg[8] & 1) << 16) |
                                 (msg[9] << 8) |
                                 msg[10];
        } else if (mm->metype >= 9 && mm->metype <= 18) {
            /* Airborne position Message */
            mm->fflag = msg[6] & (1<<2);
            mm->tflag = msg[6] & (1<<3);
            mm->altitude = decodeAC12Field(msg,&mm->unit);
            mm->raw_latitude = ((msg[6] & 3) << 15) |
                                (msg[7] << 7) |
                                (msg[8] >> 1);
            mm->raw_longitude = ((msg[8]&1) << 16) |
                                 (msg[9] << 8) |
                                 msg[10];
        } else if (mm->metype == 19 && mm->mesub >= 1 && mm->mesub <= 4) {
            /* Airborne Velocity Message */
            if (mm->mesub == 1 || mm->mesub == 2) {
                mm->ew_dir = (msg[5]&4) >> 2;
                mm->ew_velocity = ((msg[5]&3) << 8) | msg[6];
                mm->ns_dir = (msg[7]&0x80) >> 7;
                mm->ns_velocity = ((msg[7]&0x7f) << 3) | ((msg[8]&0xe0) >> 5);
                mm->vert_rate_source = (msg[8]&0x10) >> 4;
                mm->vert_rate_sign = (msg[8]&0x8) >> 3;
                mm->vert_rate = ((msg[8]&7) << 6) | ((msg[9]&0xfc) >> 2);
                /* Compute velocity and angle from the two speed
                 * components. */
                mm->velocity = sqrt(mm->ns_velocity*mm->ns_velocity+
                                    mm->ew_velocity*mm->ew_velocity);
                if (mm->velocity) {
                    int ewv = mm->ew_velocity;
                    int nsv = mm->ns_velocity;
                    double heading;

                    if (mm->ew_dir) ewv *= -1;
                    if (mm->ns_dir) nsv *= -1;
                    heading = atan2(ewv,nsv);

                    /* Convert to degrees. */
                    mm->heading = heading * 360 / (M_PI*2);
                    /* We don't want negative values but a 0-360 scale. */
                    if (mm->heading < 0) mm->heading += 360;
                } else {
                    mm->heading = 0;
                }
            } else if (mm->mesub == 3 || mm->mesub == 4) {
                mm->heading_is_valid = msg[5] & (1<<2);
                mm->heading = (360.0/128) * (((msg[5] & 3) << 5) |
                                              (msg[6] >> 3));
            }
        }
    }
    mm->phase_corrected = 0; /* Set to 1 by the caller if needed. */
}

static void displayPosition(const struct modesMessage *mm, int surface) {
    if (mm->position_valid) {
        printf("    Latitude : %.5f deg\n", mm->latitude);
        printf("    Longitude: %.5f deg\n", mm->longitude);
    } else if (surface) {
        printf("    Position : unavailable (nearby reference position needed)\n");
    } else {
        printf("    Position : waiting for matching even/odd CPR frames\n");
    }
}

/* This function gets a decoded Mode S Message and prints it on the screen
 * in a human readable format. */
void displayModesMessage(struct modesMessage *mm, int full, int show_hex) {
    int j;

    flockfile(stdout);
    terminalStyleBegin(stdout, TERM_WHITE);

    /* Handle only addresses mode first. */
    if (Modes.onlyaddr && !full) {
        printf("%02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);
        terminalStyleEnd(stdout);
        funlockfile(stdout);
        return;
    }

    /* Show the raw message. */
    if (show_hex) {
        printf("*");
        for (j = 0; j < mm->msgbits/8; j++) printf("%02x", mm->msg[j]);
        printf(";\n");
    }

    if (Modes.raw && !full) {
        terminalStyleEnd(stdout);
        fflush(stdout); /* Provide data to the reader ASAP. */
        funlockfile(stdout);
        return; /* Enough for --raw mode */
    }

    printf("CRC: %06x (%s)\n", (int)mm->crc, mm->crcok ? "ok" : "wrong");
    if (mm->errorbit != -1)
        printf("Single bit error fixed, bit %d\n", mm->errorbit);

    if (mm->msgtype == 0) {
        /* DF 0 */
        printf("DF 0: Short Air-Air Surveillance.\n");
        printf("  Altitude       : %d %s\n", mm->altitude,
            (mm->unit == MODES_UNIT_METERS) ? "meters" : "feet");
        printf("  ICAO Address   : %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);
    } else if (mm->msgtype == 4 || mm->msgtype == 20) {
        printf("DF %d: %s, Altitude Reply.\n", mm->msgtype,
            (mm->msgtype == 4) ? "Surveillance" : "Comm-B");
        printf("  Flight Status  : %s\n", fs_str[mm->fs]);
        printf("  DR             : %d\n", mm->dr);
        printf("  UM             : %d\n", mm->um);
        printf("  Altitude       : %d %s\n", mm->altitude,
            (mm->unit == MODES_UNIT_METERS) ? "meters" : "feet");
        printf("  ICAO Address   : %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);

        if (mm->msgtype == 20) {
            /* TODO: 56 bits DF20 MB additional field. */
        }
    } else if (mm->msgtype == 5 || mm->msgtype == 21) {
        printf("DF %d: %s, Identity Reply.\n", mm->msgtype,
            (mm->msgtype == 5) ? "Surveillance" : "Comm-B");
        printf("  Flight Status  : %s\n", fs_str[mm->fs]);
        printf("  DR             : %d\n", mm->dr);
        printf("  UM             : %d\n", mm->um);
        printf("  Squawk         : %d\n", mm->identity);
        printf("  ICAO Address   : %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);

        if (mm->msgtype == 21) {
            /* TODO: 56 bits DF21 MB additional field. */
        }
    } else if (mm->msgtype == 11) {
        /* DF 11 */
        printf("DF 11: All Call Reply.\n");
        printf("  Capability  : %s\n", ca_str[mm->ca]);
        printf("  ICAO Address: %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);
    } else if (mm->msgtype == 17) {
        /* DF 17 */
        printf("DF 17: ADS-B message.\n");
        printf("  Capability     : %d (%s)\n", mm->ca, ca_str[mm->ca]);
        printf("  ICAO Address   : %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);
        printf("  Extended Squitter  Type: %d\n", mm->metype);
        printf("  Extended Squitter  Sub : %d\n", mm->mesub);
        printf("  Extended Squitter  Name: %s\n",
            getMEDescription(mm->metype,mm->mesub));

        /* Decode the extended squitter message. */
        if (mm->metype >= 1 && mm->metype <= 4) {
            /* Aircraft identification. */
            char *ac_type_str[4] = {
                "Aircraft Type D",
                "Aircraft Type C",
                "Aircraft Type B",
                "Aircraft Type A"
            };

            printf("    Aircraft Type  : %s\n", ac_type_str[mm->aircraft_type]);
            printf("    Identification : %s\n", mm->flight);
        } else if (mm->metype >= 5 && mm->metype <= 8) {
            printf("    F flag   : %s\n", mm->fflag ? "odd" : "even");
            printf("    T flag   : %s\n", mm->tflag ? "UTC" : "non-UTC");
            printf("    Movement : %d", mm->movement);
            if (mm->movement_valid) {
                int speed = decodeMovementField(mm->movement);
                printf(" (%d kt)\n", speed);
            } else {
                printf(" (not available)\n");
            }
            printf("    Track    : %d degrees", mm->ground_track);
            if (!mm->ground_track_valid) printf(" (not valid)");
            printf("\n");
            displayPosition(mm, 1);
        } else if (mm->metype >= 9 && mm->metype <= 18) {
            printf("    F flag   : %s\n", mm->fflag ? "odd" : "even");
            printf("    T flag   : %s\n", mm->tflag ? "UTC" : "non-UTC");
            printf("    Altitude : %d feet\n", mm->altitude);
            displayPosition(mm, 0);
        } else if (mm->metype == 19 && mm->mesub >= 1 && mm->mesub <= 4) {
            if (mm->mesub == 1 || mm->mesub == 2) {
                /* Velocity */
                printf("    EW direction      : %d\n", mm->ew_dir);
                printf("    EW velocity       : %d\n", mm->ew_velocity);
                printf("    NS direction      : %d\n", mm->ns_dir);
                printf("    NS velocity       : %d\n", mm->ns_velocity);
                printf("    Vertical rate src : %d\n", mm->vert_rate_source);
                printf("    Vertical rate sign: %d\n", mm->vert_rate_sign);
                printf("    Vertical rate     : %d\n", mm->vert_rate);
            } else if (mm->mesub == 3 || mm->mesub == 4) {
                printf("    Heading status: %d", mm->heading_is_valid);
                printf("    Heading: %d", mm->heading);
            }
        } else {
            printf("    Unrecognized ME type: %d subtype: %d\n",
                mm->metype, mm->mesub);
        }
    } else if (mm->msgtype == 18) {
        /* DF 18: Extended Squitter from non-transponder (TIS-B, ADS-R, etc.)
         * Uses same extended squitter format as DF 17 but with CF instead of CA. */
        printf("DF 18: Extended Squitter.\n");
        printf("  Control Field  : %d\n", mm->ca);
        printf("  ICAO Address   : %02x%02x%02x\n", mm->aa1, mm->aa2, mm->aa3);
        printf("  Extended Squitter  Type: %d\n", mm->metype);
        printf("  Extended Squitter  Sub : %d\n", mm->mesub);
        printf("  Extended Squitter  Name: %s\n",
            getMEDescription(mm->metype,mm->mesub));
        if (mm->metype >= 5 && mm->metype <= 18) {
            printf("    F flag   : %s\n", mm->fflag ? "odd" : "even");
            if (mm->metype >= 9)
                printf("    Altitude : %d feet\n", mm->altitude);
            displayPosition(mm, mm->metype <= 8);
        }
    } else {
        if (Modes.check_crc)
            printf("DF %d with good CRC received "
                   "(decoding still not implemented).\n",
                mm->msgtype);
    }
    terminalStyleEnd(stdout);
    funlockfile(stdout);
}

static void captureRxGroup(struct modesMessage *mm)
{
    int index;
    int first_match = 0;
    int first_other = 0;
    int test_mode = 0;
    int frame_count = 0;

    if (!mm->crcok) return;
    pthread_mutex_lock(&rx_group_mutex);
    if (RxConsole.group.active && RxConsole.test_mode)
        RxConsole.rx_valid_messages++;
    if (mm->msgbits != MODES_LONG_MSG_BITS) {
        pthread_mutex_unlock(&rx_group_mutex);
        return;
    }
    frame_count = RxConsole.group.frame_count;
    index = rxGroupObserve(&RxConsole.group, mm->msg);
    if (index >= 0) {
        RxConsole.samples[index] = *mm;
        RxConsole.have_sample[index] = 1;
        first_match = RxConsole.group.received[index] == 1;
        test_mode = RxConsole.test_mode;
    } else if (RxConsole.group.active && mm->msgtype == 17) {
        RxConsole.other_valid_df17++;
        first_other = RxConsole.other_valid_df17 == 1;
        test_mode = RxConsole.test_mode;
    }
    pthread_mutex_unlock(&rx_group_mutex);
    if (first_match && test_mode) {
        terminalPrint(stdout, TERM_RED_BOLD,
            "\n[RX valid ADS-B] %s CRC=ok\n",
            frame_count == 2 ? (index == 0 ? "Even" : "Odd") : "Frame");
        displayModesMessage(mm, 1, 1);
    } else if (first_other && test_mode) {
        terminalPrint(stdout, TERM_RED_BOLD,
            "\n[RX valid ADS-B] unrelated frame CRC=ok\n");
        displayModesMessage(mm, 1, 1);
    }
}

static void printRxGroup(const struct rxConsoleState *state)
{
    const struct rxGroup *group = &state->group;
    uint64_t copies = 0;
    size_t j;
    int chosen = -1;
    int complete = rxGroupReceivedAll(group);

    for (j = 0; j < group->frame_count; j++) {
        copies += group->received[j];
        if (state->have_sample[j]) {
            if (chosen < 0 || state->samples[j].position_valid)
                chosen = (int)j;
        }
    }
    if (group->frame_count == 2 &&
        (chosen < 0 || !state->samples[chosen].position_valid))
        complete = 0;
    if (complete)
        terminalPrint(stdout, TERM_RED_BOLD,
            "\n----- RX task #%llu -----\n[RX valid ADS-B]\n",
            (unsigned long long)group->id);
    else if (copies > 0)
        terminalPrint(stdout, TERM_RED,
            "\n----- RX task #%llu -----\n[RX partial ADS-B] "
            "position pair or decoded result incomplete\n",
            (unsigned long long)group->id);
    else
        terminalPrint(stdout, TERM_RED,
            "\n----- RX task #%llu -----\n[RX no matching ADS-B]\n",
            (unsigned long long)group->id);

    for (j = 0; j < group->frame_count; j++) {
        char hex[ADSB_TX_FRAME_BYTES * 2 + 1];
        const char *name = group->frame_count == 2
            ? (j == 0 ? "Even" : "Odd") : "Frame";

        if (group->received[j] == 0) continue;
        adsbTxFrameHex(group->frames[j], hex);
        terminalPrint(stdout, TERM_WHITE, "  %s HEX: *%s;\n", name, hex);
    }
    if (chosen >= 0) {
        struct modesMessage sample = state->samples[chosen];
        displayModesMessage(&sample, 1, 0);
    } else {
        terminalPrint(stdout, TERM_WHITE,
            "  No matching decoded frame was received for this task.\n");
    }
    if (!complete)
        terminalPrint(stdout, TERM_GRAY,
            "  RX diagnostics during task: preambles=%lld good-crc=%lld "
            "other-valid-DF17=%llu blocks=%llu peak-u8-offset=%u/128 "
            "rail-components=%llu\n",
            state->valid_preambles_seen, state->goodcrc_seen,
            (unsigned long long)state->other_valid_df17,
            (unsigned long long)state->iq_blocks,
            state->peak_u8_offset,
            (unsigned long long)state->rail_components);
    if (group->frame_count == 2)
        terminalPrint(stdout, TERM_GRAY,
            "  RX copies: even=%llu odd=%llu (TX %s)\n",
            (unsigned long long)group->received[0],
            (unsigned long long)group->received[1],
            group->tx_ok ? "samples accepted by UHD" : "incomplete");
    else
        terminalPrint(stdout, TERM_GRAY,
            "  RX copies: %llu (TX %s)\n",
            (unsigned long long)copies,
            group->tx_ok ? "samples accepted by UHD" : "incomplete");
    if (state->test_mode) {
        uint64_t expected = state->test_bursts_completed *
            (uint64_t)Modes.tx_repeat * group->frame_count;
        terminalPrint(stdout, TERM_GRAY,
            "  TX test summary: elapsed=%.1f s bursts-started=%llu "
            "bursts-completed=%llu sent-samples=%llu burst-acks=%llu stop=%s\n",
            state->test_finished_at > state->test_started_at ?
                state->test_finished_at - state->test_started_at : 0.0,
            (unsigned long long)state->test_bursts_started,
            (unsigned long long)state->test_bursts_completed,
            (unsigned long long)state->test_sent_samples,
            (unsigned long long)state->test_burst_acks,
            state->test_manual_stop ? "manual" : "duration");
        terminalPrint(stdout, TERM_GRAY,
            "  RX test summary: crc-ok-messages=%llu "
            "crc-fail-candidates=%llu matched-copies=%llu/%llu "
            "match-rate=%.1f%% other-valid-DF17=%llu\n",
            (unsigned long long)state->rx_valid_messages,
            (unsigned long long)state->bad_crc_candidates,
            (unsigned long long)copies,
            (unsigned long long)expected,
            expected > 0 ? 100.0 * copies / expected : 0.0,
            (unsigned long long)state->other_valid_df17);
    }
}

static void maybeShowRxTestProgress(void)
{
    uint64_t started, completed, sent, acks, valid, bad, even, odd;
    double elapsed;
    int active, sending;

    pthread_mutex_lock(&rx_group_mutex);
    active = RxConsole.group.active && RxConsole.test_mode &&
        RxConsole.test_started_at > 0 && !RxConsole.group.tx_done &&
        monotonicSeconds() - RxConsole.test_last_report_at >= 1.0;
    if (active) {
        RxConsole.test_last_report_at = monotonicSeconds();
        elapsed = RxConsole.test_last_report_at - RxConsole.test_started_at;
        started = RxConsole.test_bursts_started;
        completed = RxConsole.test_bursts_completed;
        sent = RxConsole.test_sent_samples;
        acks = RxConsole.test_burst_acks;
        valid = RxConsole.rx_valid_messages;
        bad = RxConsole.bad_crc_candidates;
        even = RxConsole.group.received[0];
        odd = RxConsole.group.frame_count == 2 ?
            RxConsole.group.received[1] : 0;
        sending = started > completed;
    }
    pthread_mutex_unlock(&rx_group_mutex);
    if (!active) return;
    terminalPrint(stdout, TERM_GRAY,
        "[TX/RX test] elapsed=%.1f s TX=%s bursts=%llu/%llu "
        "sent-samples=%llu burst-acks=%llu RX-crc-ok=%llu "
        "RX-crc-fail-candidates=%llu "
        "matched-even/frame=%llu matched-odd=%llu\n",
        elapsed, sending ? "running" : "waiting", 
        (unsigned long long)completed, (unsigned long long)started,
        (unsigned long long)sent, (unsigned long long)acks,
        (unsigned long long)valid,
        (unsigned long long)bad, (unsigned long long)even,
        (unsigned long long)odd);
}

static int rxConsoleDecodedComplete(const struct rxConsoleState *state)
{
    size_t j;

    if (!rxGroupReceivedAll(&state->group)) return 0;
    if (state->group.frame_count != 2) return 1;
    for (j = 0; j < state->group.frame_count; j++)
        if (state->have_sample[j] && state->samples[j].position_valid)
            return 1;
    return 0;
}

static void maybeShowRxGroup(int force)
{
    struct rxConsoleState completed;
    int ready = 0;

    pthread_mutex_lock(&rx_group_mutex);
    if (RxConsole.group.active && RxConsole.group.tx_done &&
        (force || rxConsoleDecodedComplete(&RxConsole) ||
         rxGroupReady(&RxConsole.group, monotonicSeconds(),
             MODES_RX_GROUP_SETTLE_SECONDS))) {
        completed = RxConsole;
        completed.valid_preambles_seen =
            Modes.stat_valid_preamble - completed.valid_preambles_start;
        completed.goodcrc_seen = Modes.stat_goodcrc - completed.goodcrc_start;
        memset(&RxConsole, 0, sizeof(RxConsole));
        ready = 1;
    }
    pthread_mutex_unlock(&rx_group_mutex);
    if (!ready) return;

    printRxGroup(&completed);
    if (!shutdownRequested()) interactiveTxFinishTask(&Modes.tx_console);
}

/* Display-only RF level hint from the same u8 IQ block the decoder will use.
 * The overlap is excluded so each component is counted once. */
static void captureRxBlockLevels(void)
{
    const unsigned char *iq = Modes.data + MODES_OVERLAP_BYTES;
    uint64_t rails = 0;
    unsigned int peak = 0;
    size_t j;

    if (!Modes.tx_console_enabled || !Modes.tx_console.awaiting_result)
        return;
    for (j = 0; j < MODES_DATA_LEN; j++) {
        unsigned int offset = iq[j] > 127 ? iq[j] - 127 : 127 - iq[j];
        if (offset > peak) peak = offset;
        if (iq[j] == 0 || iq[j] >= 254) rails++;
    }
    pthread_mutex_lock(&rx_group_mutex);
    if (RxConsole.group.active) {
        RxConsole.iq_blocks++;
        RxConsole.rail_components += rails;
        if (peak > RxConsole.peak_u8_offset)
            RxConsole.peak_u8_offset = peak;
    }
    pthread_mutex_unlock(&rx_group_mutex);
}

/* Turn I/Q samples pointed by Modes.data into the magnitude vector
 * pointed by Modes.magnitude. */
void computeMagnitudeVector(void) {
    uint16_t *m = Modes.magnitude;
    unsigned char *p = Modes.data;
    uint32_t j;

    /* Compute the magnitudo vector. It's just SQRT(I^2 + Q^2), but
     * we rescale to the 0-255 range to exploit the full resolution. */
    for (j = 0; j < Modes.data_len; j += 2) {
        int i = p[j]-127;
        int q = p[j+1]-127;

        if (i < 0) i = -i;
        if (q < 0) q = -q;
        m[j/2] = Modes.maglut[i*129+q];
    }
}

/* Scale a sample value by a fixed-point factor, clamping to avoid overflow.
 * The scale is in 16384ths (so 16384 = 1.0, 32768 = 2.0, etc). */
uint16_t scaleSample(uint16_t v, uint16_t scale) {
    uint32_t result = (uint32_t)v * scale / 16384;
    return (result > 65535) ? 65535 : (uint16_t)result;
}

/* Phase enhancement algorithm.
 *
 * This function estimates whether we are sampling early or late relative to
 * the signal phase, and by how much, by examining the energy distribution
 * in the preamble. It then corrects each sample based on the decoded bit
 * value and the estimated phase offset.
 *
 * The preamble has known 1-bits at positions 0, 2, 7, 9 and known 0-bits
 * elsewhere. By looking at the energy that "leaks" into adjacent 0-bit
 * positions, we can estimate the phase offset:
 * - Energy at positions -1 and 6 indicates early sampling (we're catching
 *   some of the previous bit's energy)
 * - Energy at positions 3 and 10 indicates late sampling (we're catching
 *   some of the next bit's energy)
 *
 * Once we know the phase direction and magnitude, we walk through the
 * message and adjust each sample based on the bit value we decoded for
 * the adjacent bit.
 *
 * Original algorithm by Oliver Jowett. */
void applyPhaseCorrection(uint16_t *m) {
    int j;

    /* Measure energy in known 1-bit positions (should be high). */
    uint32_t onTime = m[0] + m[2] + m[7] + m[9];

    /* Measure energy leaking into positions before expected 1-bits.
     * This indicates we're sampling early (catching previous bit). */
    uint32_t early = (m[-1] + m[6]) * 2;

    /* Measure energy leaking into positions after expected 1-bits.
     * This indicates we're sampling late (catching next bit). */
    uint32_t late = (m[3] + m[10]) * 2;

    if (early > late) {
        /* Sampling late: each sample contains energy from the following bit.
         * Scale factor is proportional to how much we're off. */
        uint16_t scaleUp = 16384 + 16384 * early / (early + onTime);
        uint16_t scaleDown = 16384 - 16384 * early / (early + onTime);

        /* Last data sample: trailing bits are 0, so it will be low. Scale up. */
        m[MODES_PREAMBLE_US*2 + MODES_LONG_MSG_BITS*2 - 1] =
            scaleSample(m[MODES_PREAMBLE_US*2 + MODES_LONG_MSG_BITS*2 - 1], scaleUp);

        /* Walk backwards through message samples. */
        for (j = MODES_PREAMBLE_US*2 + MODES_LONG_MSG_BITS*2 - 2;
             j > MODES_PREAMBLE_US*2; j -= 2) {
            if (m[j] > m[j+1]) {
                /* This bit is 1: previous sample overlapped with high energy,
                 * so it's slightly high. Scale it down. */
                m[j-1] = scaleSample(m[j-1], scaleDown);
            } else {
                /* This bit is 0: previous sample overlapped with low energy,
                 * so it's slightly low. Scale it up. */
                m[j-1] = scaleSample(m[j-1], scaleUp);
            }
        }
    } else {
        /* Sampling early: each sample contains energy from the previous bit.
         * Scale factor is proportional to how much we're off. */
        uint16_t scaleUp = 16384 + 16384 * late / (late + onTime);
        uint16_t scaleDown = 16384 - 16384 * late / (late + onTime);

        /* First data sample: leading bits are 0, so it will be low. Scale up. */
        m[MODES_PREAMBLE_US*2] = scaleSample(m[MODES_PREAMBLE_US*2], scaleUp);

        /* Walk forwards through message samples. */
        for (j = MODES_PREAMBLE_US*2;
             j < MODES_PREAMBLE_US*2 + MODES_LONG_MSG_BITS*2 - 2; j += 2) {
            if (m[j] > m[j+1]) {
                /* This bit is 1: next sample overlapped with low energy
                 * (the 0 half of this bit), so it's slightly low. Scale up. */
                m[j+2] = scaleSample(m[j+2], scaleUp);
            } else {
                /* This bit is 0: next sample overlapped with high energy
                 * (the 1 half of this bit), so it's slightly high. Scale down. */
                m[j+2] = scaleSample(m[j+2], scaleDown);
            }
        }
    }
}

/* Detect a Mode S messages inside the magnitude buffer pointed by 'm' and of
 * size 'mlen' bytes. Every detected Mode S message is convert it into a
 * stream of bits and passed to the function to display it. */
void detectModeS(uint16_t *m, uint32_t mlen) {
    unsigned char bits[MODES_LONG_MSG_BITS];
    unsigned char msg[MODES_LONG_MSG_BITS/2];
    uint16_t aux[MODES_LONG_MSG_BITS*2];
    uint32_t j;
    int use_correction = 0;

    /* The Mode S preamble is made of impulses of 0.5 microseconds at
     * the following time offsets:
     *
     * 0   - 0.5 usec: first impulse.
     * 1.0 - 1.5 usec: second impulse.
     * 3.5 - 4   usec: third impulse.
     * 4.5 - 5   usec: last impulse.
     * 
     * Since we are sampling at 2 Mhz every sample in our magnitude vector
     * is 0.5 usec, so the preamble will look like this, assuming there is
     * an impulse at offset 0 in the array:
     *
     * 0   -----------------
     * 1   -
     * 2   ------------------
     * 3   --
     * 4   -
     * 5   --
     * 6   -
     * 7   ------------------
     * 8   --
     * 9   -------------------
     */
    for (j = 0; j < mlen - MODES_FULL_LEN*2; j++) {
        int low, high, delta, i, errors;
        int good_message = 0;

        if (use_correction) goto good_preamble; /* We already checked it. */

        /* First check of relations between the first 10 samples
         * representing a valid preamble. We don't even investigate further
         * if this simple test is not passed. */
        if (!(m[j] > m[j+1] &&
            m[j+1] < m[j+2] &&
            m[j+2] > m[j+3] &&
            m[j+3] < m[j] &&
            m[j+4] < m[j] &&
            m[j+5] < m[j] &&
            m[j+6] < m[j] &&
            m[j+7] > m[j+8] &&
            m[j+8] < m[j+9] &&
            m[j+9] > m[j+6]))
        {
            if (Modes.debug & MODES_DEBUG_NOPREAMBLE &&
                m[j] > MODES_DEBUG_NOPREAMBLE_LEVEL)
                dumpRawMessage("Unexpected ratio among first 10 samples",
                    msg, m, j);
            continue;
        }

        /* The samples between the two spikes must be < than the 2/3 of
         * the average of the high spikes level. We don't test bits too near to
         * the high levels as signals can be out of phase so part of the
         * energy can be in the near samples. */
        high = (m[j]+m[j+2]+m[j+7]+m[j+9])/6;
        if (m[j+4] >= high ||
            m[j+5] >= high)
        {
            if (Modes.debug & MODES_DEBUG_NOPREAMBLE &&
                m[j] > MODES_DEBUG_NOPREAMBLE_LEVEL)
                dumpRawMessage(
                    "Too high level in samples between 3 and 6",
                    msg, m, j);
            continue;
        }

        /* Similarly samples in the range 11-14 must be low, as it is the
         * space between the preamble and real data. Again we don't test
         * bits too near to high levels, see above. */
        if (m[j+11] >= high ||
            m[j+12] >= high ||
            m[j+13] >= high ||
            m[j+14] >= high)
        {
            if (Modes.debug & MODES_DEBUG_NOPREAMBLE &&
                m[j] > MODES_DEBUG_NOPREAMBLE_LEVEL)
                dumpRawMessage(
                    "Too high level in samples between 10 and 15",
                    msg, m, j);
            continue;
        }
        Modes.stat_valid_preamble++;

good_preamble:
        /* If the previous attempt with this message failed, retry using
         * magnitude correction. */
        if (use_correction) {
            memcpy(aux,m+j+MODES_PREAMBLE_US*2,sizeof(aux));
            /* Apply phase correction unconditionally on retry (j > 0 ensures
             * we can access m[-1] for preamble energy measurement). */
            if (j) {
                applyPhaseCorrection(m+j);
                Modes.stat_out_of_phase++;
            }
        }

        /* Decode all the next 112 bits, regardless of the actual message
         * size. We'll check the actual message type later. */
        errors = 0;
        for (i = 0; i < MODES_LONG_MSG_BITS*2; i += 2) {
            low = m[j+i+MODES_PREAMBLE_US*2];
            high = m[j+i+MODES_PREAMBLE_US*2+1];
            delta = low-high;
            if (delta < 0) delta = -delta;

            if (i > 0 && delta < 256) {
                bits[i/2] = bits[i/2-1];
            } else if (low == high) {
                /* Checking if two adiacent samples have the same magnitude
                 * is an effective way to detect if it's just random noise
                 * that was detected as a valid preamble. */
                bits[i/2] = 2; /* error */
                if (i < MODES_SHORT_MSG_BITS*2) errors++;
            } else if (low > high) {
                bits[i/2] = 1;
            } else {
                /* (low < high) for exclusion  */
                bits[i/2] = 0;
            }
        }

        /* Restore the original message if we used magnitude correction. */
        if (use_correction)
            memcpy(m+j+MODES_PREAMBLE_US*2,aux,sizeof(aux));

        /* Pack bits into bytes */
        for (i = 0; i < MODES_LONG_MSG_BITS; i += 8) {
            msg[i/8] =
                bits[i]<<7 | 
                bits[i+1]<<6 | 
                bits[i+2]<<5 | 
                bits[i+3]<<4 | 
                bits[i+4]<<3 | 
                bits[i+5]<<2 | 
                bits[i+6]<<1 | 
                bits[i+7];
        }

        int msgtype = msg[0]>>3;
        int msglen = modesMessageLenByType(msgtype)/8;

        /* Last check, high and low bits are different enough in magnitude
         * to mark this as real message and not just noise? */
        delta = 0;
        for (i = 0; i < msglen*8*2; i += 2) {
            delta += abs(m[j+i+MODES_PREAMBLE_US*2]-
                         m[j+i+MODES_PREAMBLE_US*2+1]);
        }
        delta /= msglen*4;

        /* Filter for an average delta of three is small enough to let almost
         * every kind of message to pass, but high enough to filter some
         * random noise. */
        if (delta < 10*255) {
            use_correction = 0;
            continue;
        }

        /* If we reached this point, and error is zero, we are very likely
         * with a Mode S message in our hands, but it may still be broken
         * and CRC may not be correct. This is handled by the next layer. */
        if (errors == 0 || (Modes.aggressive && errors < 3)) {
            struct modesMessage mm;

            /* Decode the received message and update statistics */
            decodeModesMessage(&mm,msg);

            /* Update statistics. */
            if (mm.crcok || use_correction) {
                if (errors == 0) Modes.stat_demodulated++;
                if (mm.errorbit == -1) {
                    if (mm.crcok)
                        Modes.stat_goodcrc++;
                    else
                        Modes.stat_badcrc++;
                } else {
                    Modes.stat_badcrc++;
                    Modes.stat_fixed++;
                    if (mm.errorbit < MODES_LONG_MSG_BITS)
                        Modes.stat_single_bit_fix++;
                    else
                        Modes.stat_two_bits_fix++;
                }
            }

            /* Output debug mode info if needed. */
            if (use_correction == 0) {
                if (Modes.debug & MODES_DEBUG_DEMOD)
                    dumpRawMessage("Demodulated with 0 errors", msg, m, j);
                else if (Modes.debug & MODES_DEBUG_BADCRC &&
                         mm.msgtype == 17 &&
                         (!mm.crcok || mm.errorbit != -1))
                    dumpRawMessage("Decoded with bad CRC", msg, m, j);
                else if (Modes.debug & MODES_DEBUG_GOODCRC && mm.crcok &&
                         mm.errorbit == -1)
                    dumpRawMessage("Decoded with good CRC", msg, m, j);
            }

            /* Skip this message if we are sure it's fine. */
            if (mm.crcok) {
                j += (MODES_PREAMBLE_US+(msglen*8))*2;
                good_message = 1;
                if (use_correction)
                    mm.phase_corrected = 1;
            }

            /* Pass data to the next layer */
            useModesMessage(&mm);
        } else {
            if (Modes.debug & MODES_DEBUG_DEMODERR && use_correction) {
                printf("The following message has %d demod errors\n", errors);
                dumpRawMessage("Demodulated with errors", msg, m, j);
            }
        }

        /* Retry with phase correction if possible. */
        if (!good_message && !use_correction) {
            j--;
            use_correction = 1;
        } else {
            use_correction = 0;
        }
    }
}

/* When a new message is available, because it was decoded from the
 * RTL device, file, or received in the TCP input port, or any other
 * way we can receive a decoded message, we call this function in order
 * to use the message.
 *
 * Basically this function passes a raw message to the upper layers for
 * further processing and visualization. */
void useModesMessage(struct modesMessage *mm) {
    if (Modes.tx_console_enabled && Modes.tx_test_duration > 0 &&
        !mm->crcok && mm->msgtype == 17 &&
        mm->msgbits == MODES_LONG_MSG_BITS) {
        int show = 0;
        pthread_mutex_lock(&rx_group_mutex);
        if (RxConsole.group.active && RxConsole.test_mode) {
            double now = monotonicSeconds();
            RxConsole.bad_crc_candidates++;
            if (now - RxConsole.last_bad_print_at >= 1.0) {
                RxConsole.last_bad_print_at = now;
                show = 1;
            }
        }
        pthread_mutex_unlock(&rx_group_mutex);
        if (show) {
            char hex[ADSB_TX_FRAME_BYTES * 2 + 1];
            adsbTxFrameHex(mm->msg, hex);
            terminalPrint(stdout, TERM_RED,
                "\n[RX candidate CRC fail] DF17 (sample; may be noise)\n");
            terminalPrint(stdout, TERM_WHITE, "  HEX: *%s; CRC=fail\n", hex);
        }
    }
    mm->position_valid = 0;
    if (!Modes.stats && (Modes.check_crc == 0 || mm->crcok)) {
        int show_position = (Modes.tx_console_enabled ||
            (!Modes.raw && !Modes.onlyaddr)) && mm->crcok &&
            (mm->msgtype == 17 || mm->msgtype == 18) &&
            mm->metype >= 5 && mm->metype <= 18;

        /* Track aircrafts in interactive mode or if the HTTP
         * interface is enabled. */
        if (Modes.interactive || Modes.stat_http_requests > 0 ||
            Modes.stat_sbs_connections > 0 || show_position) {
            struct aircraft *a = interactiveReceiveData(mm);
            if (a && Modes.stat_sbs_connections > 0) modesSendSBSOutput(mm, a);  /* Feed SBS output clients. */
        }
        /* Keep RX running, but show only one result for the active console
         * task instead of printing every repeated RF frame. */
        if (Modes.tx_console_enabled) {
            captureRxGroup(mm);
        } else if (!Modes.interactive) {
            displayModesMessage(mm, 0, 1);
            if (!Modes.raw && !Modes.onlyaddr) printf("\n");
        }
        /* Send data to connected clients. */
        if (Modes.net) {
            modesSendRawOutput(mm);  /* Feed raw output clients. */
        }
    }
}

/* ========================= Interactive mode =============================== */

/* Return a new aircraft structure for the interactive mode linked list
 * of aircrafts. */
struct aircraft *interactiveCreateAircraft(uint32_t addr) {
    struct aircraft *a = malloc(sizeof(*a));

    a->addr = addr;
    snprintf(a->hexaddr,sizeof(a->hexaddr),"%06x",(int)addr);
    a->flight[0] = '\0';
    a->altitude = 0;
    a->speed = 0;
    a->track = 0;
    a->odd_cprlat = 0;
    a->odd_cprlon = 0;
    a->odd_cprtime = 0;
    a->even_cprlat = 0;
    a->even_cprlon = 0;
    a->even_cprtime = 0;
    a->lat = 0;
    a->lon = 0;
    a->seen = time(NULL);
    a->messages = 0;
    a->next = NULL;
    return a;
}

/* Return the aircraft with the specified address, or NULL if no aircraft
 * exists with this address. */
struct aircraft *interactiveFindAircraft(uint32_t addr) {
    struct aircraft *a = Modes.aircrafts;

    while(a) {
        if (a->addr == addr) return a;
        a = a->next;
    }
    return NULL;
}

/* Always positive MOD operation, used for CPR decoding. */
int cprModFunction(int a, int b) {
    int res = a % b;
    if (res < 0) res += b;
    return res;
}

/* The NL function uses the precomputed table from 1090-WP-9-14 */
int cprNLFunction(double lat) {

    if (lat < 0) lat = -lat; /* Table is simmetric about the equator. */
    if (lat < 10.47047130) return 59;
    if (lat < 14.82817437) return 58;
    if (lat < 18.18626357) return 57;
    if (lat < 21.02939493) return 56;
    if (lat < 23.54504487) return 55;
    if (lat < 25.82924707) return 54;
    if (lat < 27.93898710) return 53;
    if (lat < 29.91135686) return 52;
    if (lat < 31.77209708) return 51;
    if (lat < 33.53993436) return 50;
    if (lat < 35.22899598) return 49;
    if (lat < 36.85025108) return 48;
    if (lat < 38.41241892) return 47;
    if (lat < 39.92256684) return 46;
    if (lat < 41.38651832) return 45;
    if (lat < 42.80914012) return 44;
    if (lat < 44.19454951) return 43;
    if (lat < 45.54626723) return 42;
    if (lat < 46.86733252) return 41;
    if (lat < 48.16039128) return 40;
    if (lat < 49.42776439) return 39;
    if (lat < 50.67150166) return 38;
    if (lat < 51.89342469) return 37;
    if (lat < 53.09516153) return 36;
    if (lat < 54.27817472) return 35;
    if (lat < 55.44378444) return 34;
    if (lat < 56.59318756) return 33;
    if (lat < 57.72747354) return 32;
    if (lat < 58.84763776) return 31;
    if (lat < 59.95459277) return 30;
    if (lat < 61.04917774) return 29;
    if (lat < 62.13216659) return 28;
    if (lat < 63.20427479) return 27;
    if (lat < 64.26616523) return 26;
    if (lat < 65.31845310) return 25;
    if (lat < 66.36171008) return 24;
    if (lat < 67.39646774) return 23;
    if (lat < 68.42322022) return 22;
    if (lat < 69.44242631) return 21;
    if (lat < 70.45451075) return 20;
    if (lat < 71.45986473) return 19;
    if (lat < 72.45884545) return 18;
    if (lat < 73.45177442) return 17;
    if (lat < 74.43893416) return 16;
    if (lat < 75.42056257) return 15;
    if (lat < 76.39684391) return 14;
    if (lat < 77.36789461) return 13;
    if (lat < 78.33374083) return 12;
    if (lat < 79.29428225) return 11;
    if (lat < 80.24923213) return 10;
    if (lat < 81.19801349) return 9;
    if (lat < 82.13956981) return 8;
    if (lat < 83.07199445) return 7;
    if (lat < 83.99173563) return 6;
    if (lat < 84.89166191) return 5;
    if (lat < 85.75541621) return 4;
    if (lat < 86.53536998) return 3;
    if (lat < 87.00000000) return 2;
    else return 1;
}

int cprNFunction(double lat, int isodd) {
    int nl = cprNLFunction(lat) - isodd;
    if (nl < 1) nl = 1;
    return nl;
}

double cprDlonFunction(double lat, int isodd) {
    return 360.0 / cprNFunction(lat, isodd);
}

/* This algorithm comes from:
 * http://www.lll.lu/~edward/edward/adsb/DecodingADSBposition.html.
 *
 *
 * A few remarks:
 * 1) 131072 is 2^17 since CPR latitude and longitude are encoded in 17 bits.
 * 2) We assume that we always received the odd packet as last packet for
 *    simplicity. This may provide a position that is less fresh of a few
 *    seconds.
 */
int decodeCPR(struct aircraft *a) {
    const double AirDlat0 = 360.0 / 60;
    const double AirDlat1 = 360.0 / 59;
    double lat0 = a->even_cprlat;
    double lat1 = a->odd_cprlat;
    double lon0 = a->even_cprlon;
    double lon1 = a->odd_cprlon;

    /* Compute the Latitude Index "j" */
    int j = floor(((59*lat0 - 60*lat1) / 131072) + 0.5);
    double rlat0 = AirDlat0 * (cprModFunction(j,60) + lat0 / 131072);
    double rlat1 = AirDlat1 * (cprModFunction(j,59) + lat1 / 131072);

    if (rlat0 >= 270) rlat0 -= 360;
    if (rlat1 >= 270) rlat1 -= 360;

    /* Check that both are in the same latitude zone, or abort. */
    if (cprNLFunction(rlat0) != cprNLFunction(rlat1)) return 0;

    /* Compute ni and the longitude index m */
    if (a->even_cprtime > a->odd_cprtime) {
        /* Use even packet. */
        int ni = cprNFunction(rlat0,0);
        int m = floor((((lon0 * (cprNLFunction(rlat0)-1)) -
                        (lon1 * cprNLFunction(rlat0))) / 131072) + 0.5);
        a->lon = cprDlonFunction(rlat0,0) * (cprModFunction(m,ni)+lon0/131072);
        a->lat = rlat0;
    } else {
        /* Use odd packet. */
        int ni = cprNFunction(rlat1,1);
        int m = floor((((lon0 * (cprNLFunction(rlat1)-1)) -
                        (lon1 * cprNLFunction(rlat1))) / 131072.0) + 0.5);
        a->lon = cprDlonFunction(rlat1,1) * (cprModFunction(m,ni)+lon1/131072);
        a->lat = rlat1;
    }
    if (a->lon > 180) a->lon -= 360;
    return 1;
}

/* Decode surface CPR position using local decoding with reference position.
 *
 * Surface position messages use a different CPR encoding than airborne:
 * - Latitude zones cover 90 degrees instead of 360 degrees
 * - Only 17 bits are transmitted, but the encoding conceptually uses 19 bits,
 *   so there is inherent ambiguity requiring a reference position
 *
 * The reference position must be within 45 nautical miles of the true position
 * for unambiguous decoding. We use the average of all airborne positions we've
 * decoded as our reference, which works because if we can receive surface
 * traffic at an airport, we almost certainly receive airborne traffic too.
 *
 * This function uses local (relative) decoding with a single message, which
 * requires a reference position but doesn't need even/odd pairs. */
int decodeCPRSurface(struct aircraft *a, int fflag, int raw_lat, int raw_lon) {
    const double SurfDlat0 = 90.0 / 60;
    const double SurfDlat1 = 90.0 / 59;
    double dlat = fflag ? SurfDlat1 : SurfDlat0;
    double ref_lat = Modes.ref_lat;
    double ref_lon = Modes.ref_lon;
    double lat, lon;
    int j, ni, m;

    /* No reference position yet, can't decode surface position. */
    if (Modes.ref_count == 0) return 0;

    /* Compute latitude index j from reference latitude. */
    j = (int)floor(ref_lat / dlat) +
        (int)floor(0.5 + cprModFunction((int)ref_lat, (int)dlat) / dlat -
                   (double)raw_lat / 131072);

    lat = dlat * (j + (double)raw_lat / 131072);

    /* Pick the latitude solution closest to the reference. We may need to
     * try ±90 degrees since surface encoding covers only 90 degrees. */
    if (fabs(lat - ref_lat) > 45) {
        if (lat > ref_lat) lat -= 90;
        else lat += 90;
    }

    /* Sanity check: latitude must be in valid range. */
    if (lat < -90 || lat > 90) return 0;

    /* Compute longitude. */
    ni = cprNFunction(lat, fflag);
    if (ni == 0) ni = 1;  /* Avoid division by zero near poles. */
    m = (int)floor(ref_lon / (90.0 / ni)) +
        (int)floor(0.5 + cprModFunction((int)ref_lon, (int)(90.0 / ni)) /
                   (90.0 / ni) - (double)raw_lon / 131072);
    lon = (90.0 / ni) * (m + (double)raw_lon / 131072);

    /* Pick the longitude solution closest to reference. Surface encoding
     * covers only 90 degrees, so we may need to adjust by ±90 or ±180. */
    while (lon > ref_lon + 45) lon -= 90;
    while (lon < ref_lon - 45) lon += 90;

    /* Normalize longitude to -180..180 range. */
    if (lon > 180) lon -= 360;
    if (lon < -180) lon += 360;

    a->lat = lat;
    a->lon = lon;
    return 1;
}

/* Decode ground speed from surface movement field.
 * Returns speed in knots, or -1 if speed is not available. */
int decodeMovementField(int movement) {
    if (movement == 0) return -1;           /* Not available */
    if (movement == 1) return 0;            /* Stopped (< 0.125 kt) */
    if (movement <= 8) return (movement - 2) * 0.125 + 0.125;  /* 0.125-1 kt */
    if (movement <= 12) return (movement - 9) * 0.25 + 1;      /* 1-2 kt */
    if (movement <= 38) return (movement - 13) * 0.5 + 2;      /* 2-15 kt */
    if (movement <= 93) return (movement - 39) + 15;           /* 15-70 kt */
    if (movement <= 108) return (movement - 94) * 2 + 70;      /* 70-100 kt */
    if (movement <= 123) return (movement - 109) * 5 + 100;    /* 100-175 kt */
    return 175;  /* >= 175 kt */
}

/* Receive new messages and populate the interactive mode with more info. */
struct aircraft *interactiveReceiveData(struct modesMessage *mm) {
    uint32_t addr;
    struct aircraft *a, *aux;

    mm->position_valid = 0;
    if (Modes.check_crc && mm->crcok == 0) return NULL;
    addr = (mm->aa1 << 16) | (mm->aa2 << 8) | mm->aa3;

    /* Loookup our aircraft or create a new one. */
    a = interactiveFindAircraft(addr);
    if (!a) {
        a = interactiveCreateAircraft(addr);
        a->next = Modes.aircrafts;
        Modes.aircrafts = a;
    } else {
        /* If it is an already known aircraft, move it on head
         * so we keep aircrafts ordered by received message time.
         *
         * However move it on head only if at least one second elapsed
         * since the aircraft that is currently on head sent a message,
         * othewise with multiple aircrafts at the same time we have an
         * useless shuffle of positions on the screen. */
        if (0 && Modes.aircrafts != a && (time(NULL) - a->seen) >= 1) {
            aux = Modes.aircrafts;
            while(aux->next != a) aux = aux->next;
            /* Now we are a node before the aircraft to remove. */
            aux->next = aux->next->next; /* removed. */
            /* Add on head */
            a->next = Modes.aircrafts;
            Modes.aircrafts = a;
        }
    }

    a->seen = time(NULL);
    a->messages++;

    if (mm->msgtype == 0 || mm->msgtype == 4 || mm->msgtype == 20) {
        a->altitude = mm->altitude;
    } else if (mm->msgtype == 17 || mm->msgtype == 18) {
        if (mm->metype >= 1 && mm->metype <= 4) {
            memcpy(a->flight, mm->flight, sizeof(a->flight));
        } else if (mm->metype >= 9 && mm->metype <= 18) {
            a->altitude = mm->altitude;
            if (mm->fflag) {
                a->odd_cprlat = mm->raw_latitude;
                a->odd_cprlon = mm->raw_longitude;
                a->odd_cprtime = mstime();
            } else {
                a->even_cprlat = mm->raw_latitude;
                a->even_cprlon = mm->raw_longitude;
                a->even_cprtime = mstime();
            }
            /* If the two data is less than 10 seconds apart, compute
             * the position. */
            if (a->even_cprtime && a->odd_cprtime &&
                llabs(a->even_cprtime - a->odd_cprtime) <= 10000) {
                double prev_lat = a->lat;
                double prev_lon = a->lon;
                if (decodeCPR(a)) {
                    mm->position_valid = 1;
                    mm->latitude = a->lat;
                    mm->longitude = a->lon;
                }
                /* If we successfully decoded a new position, update the
                 * receiver reference position. This is used to decode
                 * surface positions which require a nearby reference. */
                if (a->lat != prev_lat || a->lon != prev_lon) {
                    if (Modes.ref_count == 0) {
                        Modes.ref_lat = a->lat;
                        Modes.ref_lon = a->lon;
                    } else {
                        /* Incremental average update. */
                        Modes.ref_lat += (a->lat - Modes.ref_lat) /
                                         (Modes.ref_count + 1);
                        Modes.ref_lon += (a->lon - Modes.ref_lon) /
                                         (Modes.ref_count + 1);
                    }
                    /* Cap at 10000 so the average can adapt if antenna moves. */
                    if (Modes.ref_count < 10000) Modes.ref_count++;
                }
            }
        } else if (mm->metype >= 5 && mm->metype <= 8) {
            /* Surface position message. Only decode if we have a reference
             * position from earlier airborne position decodes. Without a
             * reference, surface CPR decoding is ambiguous. */
            if (Modes.ref_count) {
                if (mm->ground_track_valid) a->track = mm->ground_track;
                if (mm->movement_valid)
                    a->speed = decodeMovementField(mm->movement);
                a->altitude = 0;  /* On ground. */
                if (decodeCPRSurface(a, mm->fflag, mm->raw_latitude,
                    mm->raw_longitude)) {
                    mm->position_valid = 1;
                    mm->latitude = a->lat;
                    mm->longitude = a->lon;
                }
            }
        } else if (mm->metype == 19) {
            if (mm->mesub == 1 || mm->mesub == 2) {
                a->speed = mm->velocity;
                a->track = mm->heading;
            }
        }
    }
    return a;
}

/* Show the currently captured interactive data on screen. */
void interactiveShowData(void) {
    struct aircraft *a = Modes.aircrafts;
    time_t now = time(NULL);
    char progress[4];
    int count = 0;

    memset(progress,' ',3);
    progress[time(NULL)%3] = '.';
    progress[3] = '\0';

    flockfile(stdout);
    printf("\x1b[H\x1b[2J");    /* Clear the screen */
    terminalStyleBegin(stdout, TERM_WHITE);
    printf(
"Hex    Flight   Altitude  Speed   Lat       Lon       Track  Messages Seen %s\n"
"--------------------------------------------------------------------------------\n",
        progress);

    while(a && count < Modes.interactive_rows) {
        int altitude = a->altitude, speed = a->speed;

        /* Convert units to metric if --metric was specified. */
        if (Modes.metric) {
            altitude /= 3.2828;
            speed *= 1.852;
        }

        printf("%-6s %-8s %-9d %-7d %-7.03f   %-7.03f   %-3d   %-9ld %d sec\n",
            a->hexaddr, a->flight, altitude, speed,
            a->lat, a->lon, a->track, a->messages,
            (int)(now - a->seen));
        a = a->next;
        count++;
    }
    terminalStyleEnd(stdout);
    funlockfile(stdout);
}

/* When in interactive mode If we don't receive new nessages within
 * MODES_INTERACTIVE_TTL seconds we remove the aircraft from the list. */
void interactiveRemoveStaleAircrafts(void) {
    struct aircraft *a = Modes.aircrafts;
    struct aircraft *prev = NULL;
    time_t now = time(NULL);

    while(a) {
        if ((now - a->seen) > Modes.interactive_ttl) {
            struct aircraft *next = a->next;
            /* Remove the element from the linked list, with care
             * if we are removing the first element. */
            free(a);
            if (!prev)
                Modes.aircrafts = next;
            else
                prev->next = next;
            a = next;
        } else {
            prev = a;
            a = a->next;
        }
    }
}

/* ============================== Snip mode ================================= */

/* Get raw IQ samples and filter everything is < than the specified level
 * for more than 256 samples in order to reduce example file size. */
void snipMode(int level) {
    int i, q;
    long long c = 0;

    while ((i = getchar()) != EOF && (q = getchar()) != EOF) {
        if (abs(i-127) < level && abs(q-127) < level) {
            c++;
            if (c > MODES_PREAMBLE_US*4) continue;
        } else {
            c = 0;
        }
        putchar(i);
        putchar(q);
    }
}

/* ============================= Networking =================================
 * Note: here we risregard any kind of good coding practice in favor of
 * extreme simplicity, that is:
 *
 * 1) We only rely on the kernel buffers for our I/O without any kind of
 *    user space buffering.
 * 2) We don't register any kind of event handler, from time to time a
 *    function gets called and we accept new connections. All the rest is
 *    handled via non-blocking I/O and manually pulling clients to see if
 *    they have something new to share with us when reading is needed.
 */

#define MODES_NET_SERVICE_RAWO 0
#define MODES_NET_SERVICE_RAWI 1
#define MODES_NET_SERVICE_HTTP 2
#define MODES_NET_SERVICE_SBS 3
#define MODES_NET_SERVICES_NUM 4
struct {
    char *descr;
    int *socket;
    int port;
} modesNetServices[MODES_NET_SERVICES_NUM] = {
    {"Raw TCP output", &Modes.ros, MODES_NET_OUTPUT_RAW_PORT},
    {"Raw TCP input", &Modes.ris, MODES_NET_INPUT_RAW_PORT},
    {"HTTP server", &Modes.https, MODES_NET_HTTP_PORT},
    {"Basestation TCP output", &Modes.sbsos, MODES_NET_OUTPUT_SBS_PORT}
};

/* Networking "stack" initialization. */
int modesInitNet(void) {
    int j;

    memset(Modes.clients,0,sizeof(Modes.clients));
    Modes.maxfd = -1;

    for (j = 0; j < MODES_NET_SERVICES_NUM; j++) {
        int s = anetTcpServer(Modes.aneterr, modesNetServices[j].port, NULL);
        if (s == -1) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Error opening the listening port %d (%s): %s\n",
                modesNetServices[j].port,
                modesNetServices[j].descr,
                strerror(errno));
            return -1;
        }
        anetNonBlock(Modes.aneterr, s);
        *modesNetServices[j].socket = s;
    }

    signal(SIGPIPE, SIG_IGN);
    return 0;
}

/* This function gets called from time to time when the decoding thread is
 * awakened by new data arriving. This usually happens a few times every
 * second. */
void modesAcceptClients(void) {
    int fd, port;
    unsigned int j;
    struct client *c;

    for (j = 0; j < MODES_NET_SERVICES_NUM; j++) {
        fd = anetTcpAccept(Modes.aneterr, *modesNetServices[j].socket,
                           NULL, &port);
        if (fd == -1) {
            if (Modes.debug & MODES_DEBUG_NET && errno != EAGAIN)
                printf("Accept %d: %s\n", *modesNetServices[j].socket,
                       strerror(errno));
            continue;
        }

        if (fd >= MODES_NET_MAX_FD) {
            close(fd);
            return; /* Max number of clients reached. */
        }

        anetNonBlock(Modes.aneterr, fd);
        c = malloc(sizeof(*c));
        c->service = *modesNetServices[j].socket;
        c->fd = fd;
        c->buflen = 0;
        Modes.clients[fd] = c;
        anetSetSendBuffer(Modes.aneterr,fd,MODES_NET_SNDBUF_SIZE);

        if (Modes.maxfd < fd) Modes.maxfd = fd;
        if (*modesNetServices[j].socket == Modes.sbsos)
            Modes.stat_sbs_connections++;

        j--; /* Try again with the same listening port. */

        if (Modes.debug & MODES_DEBUG_NET)
            printf("Created new client %d\n", fd);
    }
}

/* On error free the client, collect the structure, adjust maxfd if needed. */
void modesFreeClient(int fd) {
    close(fd);
    free(Modes.clients[fd]);
    Modes.clients[fd] = NULL;

    if (Modes.debug & MODES_DEBUG_NET)
        printf("Closing client %d\n", fd);

    /* If this was our maxfd, scan the clients array to find the new max.
     * Note that we are sure there is no active fd greater than the closed
     * fd, so we scan from fd-1 to 0. */
    if (Modes.maxfd == fd) {
        int j;

        Modes.maxfd = -1;
        for (j = fd-1; j >= 0; j--) {
            if (Modes.clients[j]) {
                Modes.maxfd = j;
                break;
            }
        }
    }
}

/* Send the specified message to all clients listening for a given service. */
void modesSendAllClients(int service, void *msg, int len) {
    int j;
    struct client *c;

    for (j = 0; j <= Modes.maxfd; j++) {
        c = Modes.clients[j];
        if (c && c->service == service) {
            int nwritten = write(j, msg, len);
            if (nwritten != len) {
                modesFreeClient(j);
            }
        }
    }
}

/* Write raw output to TCP clients. */
void modesSendRawOutput(struct modesMessage *mm) {
    char msg[128], *p = msg;
    int j;

    *p++ = '*';
    for (j = 0; j < mm->msgbits/8; j++) {
        sprintf(p, "%02X", mm->msg[j]);
        p += 2;
    }
    *p++ = ';';
    *p++ = '\n';
    modesSendAllClients(Modes.ros, msg, p-msg);
}


/* Write SBS output to TCP clients. */
void modesSendSBSOutput(struct modesMessage *mm, struct aircraft *a) {
    char msg[256], *p = msg;
    int emergency = 0, ground = 0, alert = 0, spi = 0;

    if (mm->msgtype == 4 || mm->msgtype == 5 || mm->msgtype == 21) {
        /* Node: identity is calculated/kept in base10 but is actually
         * octal (07500 is represented as 7500) */
        if (mm->identity == 7500 || mm->identity == 7600 ||
            mm->identity == 7700) emergency = -1;
        if (mm->fs == 1 || mm->fs == 3) ground = -1;
        if (mm->fs == 2 || mm->fs == 3 || mm->fs == 4) alert = -1;
        if (mm->fs == 4 || mm->fs == 5) spi = -1;
    }

    if (mm->msgtype == 0) {
        p += sprintf(p, "MSG,5,,,%02X%02X%02X,,,,,,,%d,,,,,,,,,,",
        mm->aa1, mm->aa2, mm->aa3, mm->altitude);
    } else if (mm->msgtype == 4) {
        p += sprintf(p, "MSG,5,,,%02X%02X%02X,,,,,,,%d,,,,,,,%d,%d,%d,%d",
        mm->aa1, mm->aa2, mm->aa3, mm->altitude, alert, emergency, spi, ground);
    } else if (mm->msgtype == 5) {
        p += sprintf(p, "MSG,6,,,%02X%02X%02X,,,,,,,,,,,,,%d,%d,%d,%d,%d",
        mm->aa1, mm->aa2, mm->aa3, mm->identity, alert, emergency, spi, ground);
    } else if (mm->msgtype == 11) {
        p += sprintf(p, "MSG,8,,,%02X%02X%02X,,,,,,,,,,,,,,,,,",
        mm->aa1, mm->aa2, mm->aa3);
    } else if ((mm->msgtype == 17 || mm->msgtype == 18) && mm->metype == 4) {
        p += sprintf(p, "MSG,1,,,%02X%02X%02X,,,,,,%s,,,,,,,,0,0,0,0",
        mm->aa1, mm->aa2, mm->aa3, mm->flight);
    } else if ((mm->msgtype == 17 || mm->msgtype == 18) && mm->metype >= 9 && mm->metype <= 18) {
        if (a->lat == 0 && a->lon == 0)
            p += sprintf(p, "MSG,3,,,%02X%02X%02X,,,,,,,%d,,,,,,,0,0,0,0",
            mm->aa1, mm->aa2, mm->aa3, mm->altitude);
        else
            p += sprintf(p, "MSG,3,,,%02X%02X%02X,,,,,,,%d,,,%1.5f,%1.5f,,,"
                            "0,0,0,0",
            mm->aa1, mm->aa2, mm->aa3, mm->altitude, a->lat, a->lon);
    } else if ((mm->msgtype == 17 || mm->msgtype == 18) && mm->metype == 19 && mm->mesub == 1) {
        int vr = (mm->vert_rate_sign==0?1:-1) * (mm->vert_rate-1) * 64;

        p += sprintf(p, "MSG,4,,,%02X%02X%02X,,,,,,,,%d,%d,,,%i,,0,0,0,0",
        mm->aa1, mm->aa2, mm->aa3, a->speed, a->track, vr);
    } else if (mm->msgtype == 21) {
        p += sprintf(p, "MSG,6,,,%02X%02X%02X,,,,,,,,,,,,,%d,%d,%d,%d,%d",
        mm->aa1, mm->aa2, mm->aa3, mm->identity, alert, emergency, spi, ground);
    } else {
        return;
    }

    *p++ = '\n';
    modesSendAllClients(Modes.sbsos, msg, p-msg);
}

/* Turn an hex digit into its 4 bit decimal value.
 * Returns -1 if the digit is not in the 0-F range. */
int hexDigitVal(int c) {
    c = tolower(c);
    if (c >= '0' && c <= '9') return c-'0';
    else if (c >= 'a' && c <= 'f') return c-'a'+10;
    else return -1;
}

/* This function decodes a string representing a Mode S message in
 * raw hex format like: *8D4B969699155600E87406F5B69F;
 * The string is supposed to be at the start of the client buffer
 * and null-terminated.
 * 
 * The message is passed to the higher level layers, so it feeds
 * the selected screen output, the network output and so forth.
 * 
 * If the message looks invalid is silently discarded.
 *
 * The function always returns 0 (success) to the caller as there is
 * no case where we want broken messages here to close the client
 * connection. */
int decodeHexMessage(struct client *c) {
    char *hex = c->buf;
    int l = strlen(hex), j;
    unsigned char msg[MODES_LONG_MSG_BYTES];
    struct modesMessage mm;

    /* Remove spaces on the left and on the right. */
    while(l && isspace(hex[l-1])) {
        hex[l-1] = '\0';
        l--;
    }
    while(isspace(*hex)) {
        hex++;
        l--;
    }

    /* Turn the message into binary. */
    if (l < 2 || hex[0] != '*' || hex[l-1] != ';') return 0;
    hex++; l-=2; /* Skip * and ; */
    if (l > MODES_LONG_MSG_BYTES*2) return 0; /* Too long message... broken. */
    for (j = 0; j < l; j += 2) {
        int high = hexDigitVal(hex[j]);
        int low = hexDigitVal(hex[j+1]);

        if (high == -1 || low == -1) return 0;
        msg[j/2] = (high<<4) | low;
    }
    decodeModesMessage(&mm,msg);
    useModesMessage(&mm);
    return 0;
}

/* Return a description of planes in json. */
char *aircraftsToJson(int *len) {
    struct aircraft *a = Modes.aircrafts;
    int buflen = 1024; /* The initial buffer is incremented as needed. */
    char *buf = malloc(buflen), *p = buf;
    int l;

    l = snprintf(p,buflen,"[\n");
    p += l; buflen -= l;
    while(a) {
        int altitude = a->altitude, speed = a->speed;

        /* Convert units to metric if --metric was specified. */
        if (Modes.metric) {
            altitude /= 3.2828;
            speed *= 1.852;
        }

        if (a->lat != 0 && a->lon != 0) {
            l = snprintf(p,buflen,
                "{\"hex\":\"%s\", \"flight\":\"%s\", \"lat\":%f, "
                "\"lon\":%f, \"altitude\":%d, \"track\":%d, "
                "\"speed\":%d},\n",
                a->hexaddr, a->flight, a->lat, a->lon, altitude, a->track,
                speed);
            p += l; buflen -= l;
            /* Resize if needed. */
            if (buflen < 256) {
                int used = p-buf;
                buflen += 1024; /* Our increment. */
                buf = realloc(buf,used+buflen);
                p = buf+used;
            }
        }
        a = a->next;
    }
    /* Remove the final comma if any, and closes the json array. */
    if (*(p-2) == ',') {
        *(p-2) = '\n';
        p--;
        buflen++;
    }
    l = snprintf(p,buflen,"]\n");
    p += l; buflen -= l;

    *len = p-buf;
    return buf;
}

#define MODES_CONTENT_TYPE_HTML "text/html;charset=utf-8"
#define MODES_CONTENT_TYPE_JSON "application/json;charset=utf-8"

/* Get an HTTP request header and write the response to the client.
 * Again here we assume that the socket buffer is enough without doing
 * any kind of userspace buffering.
 *
 * Returns 1 on error to signal the caller the client connection should
 * be closed. */
int handleHTTPRequest(struct client *c) {
    char hdr[512];
    int clen, hdrlen;
    int httpver, keepalive;
    char *p, *url, *content;
    char *ctype;

    if (Modes.debug & MODES_DEBUG_NET)
        printf("\nHTTP request: %s\n", c->buf);

    /* Minimally parse the request. */
    httpver = (strstr(c->buf, "HTTP/1.1") != NULL) ? 11 : 10;
    if (httpver == 10) {
        /* HTTP 1.0 defaults to close, unless otherwise specified. */
        keepalive = strstr(c->buf, "Connection: keep-alive") != NULL;
    } else if (httpver == 11) {
        /* HTTP 1.1 defaults to keep-alive, unless close is specified. */
        keepalive = strstr(c->buf, "Connection: close") == NULL;
    }

    /* Identify he URL. */
    p = strchr(c->buf,' ');
    if (!p) return 1; /* There should be the method and a space... */
    url = ++p; /* Now this should point to the requested URL. */
    p = strchr(p, ' ');
    if (!p) return 1; /* There should be a space before HTTP/... */
    *p = '\0';

    if (Modes.debug & MODES_DEBUG_NET) {
        printf("\nHTTP keep alive: %d\n", keepalive);
        printf("HTTP requested URL: %s\n\n", url);
    }

    /* Select the content to send, we have just two so far:
     * "/" -> Our google map application.
     * "/data.json" -> Our ajax request to update planes. */
    if (strstr(url, "/data.json")) {
        content = aircraftsToJson(&clen);
        ctype = MODES_CONTENT_TYPE_JSON;
    } else {
        struct stat sbuf;
        int fd = -1;

        if (stat("gmap.html",&sbuf) != -1 &&
            (fd = open("gmap.html",O_RDONLY)) != -1)
        {
            content = malloc(sbuf.st_size);
            if (read(fd,content,sbuf.st_size) == -1) {
                snprintf(content,sbuf.st_size,"Error reading from file: %s",
                    strerror(errno));
            }
            clen = sbuf.st_size;
        } else {
            char buf[128];

            clen = snprintf(buf,sizeof(buf),"Error opening HTML file: %s",
                strerror(errno));
            content = strdup(buf);
        }
        if (fd != -1) close(fd);
        ctype = MODES_CONTENT_TYPE_HTML;
    }

    /* Create the header and send the reply. */
    hdrlen = snprintf(hdr, sizeof(hdr),
        "HTTP/1.1 200 OK\r\n"
        "Server: Dump1090\r\n"
        "Content-Type: %s\r\n"
        "Connection: %s\r\n"
        "Content-Length: %d\r\n"
        "Access-Control-Allow-Origin: *\r\n"
        "\r\n",
        ctype,
        keepalive ? "keep-alive" : "close",
        clen);

    if (Modes.debug & MODES_DEBUG_NET)
        printf("HTTP Reply header:\n%s", hdr);

    /* Send header and content. */
    if (write(c->fd, hdr, hdrlen) != hdrlen ||
        write(c->fd, content, clen) != clen)
    {
        free(content);
        return 1;
    }
    free(content);
    Modes.stat_http_requests++;
    return !keepalive;
}

/* This function polls the clients using read() in order to receive new
 * messages from the net.
 *
 * The message is supposed to be separated by the next message by the
 * separator 'sep', that is a null-terminated C string.
 *
 * Every full message received is decoded and passed to the higher layers
 * calling the function 'handler'.
 *
 * The handelr returns 0 on success, or 1 to signal this function we
 * should close the connection with the client in case of non-recoverable
 * errors. */
void modesReadFromClient(struct client *c, char *sep,
                         int(*handler)(struct client *))
{
    while(1) {
        int left = MODES_CLIENT_BUF_SIZE - c->buflen;
        int nread = read(c->fd, c->buf+c->buflen, left);
        int fullmsg = 0;
        int i;
        char *p;

        if (nread <= 0) {
            if (nread == 0 || errno != EAGAIN) {
                /* Error, or end of file. */
                modesFreeClient(c->fd);
            }
            break; /* Serve next client. */
        }
        c->buflen += nread;

        /* Always null-term so we are free to use strstr() */
        c->buf[c->buflen] = '\0';

        /* If there is a complete message there must be the separator 'sep'
         * in the buffer, note that we full-scan the buffer at every read
         * for simplicity. */
        while ((p = strstr(c->buf, sep)) != NULL) {
            i = p - c->buf; /* Turn it as an index inside the buffer. */
            c->buf[i] = '\0'; /* Te handler expects null terminated strings. */
            /* Call the function to process the message. It returns 1
             * on error to signal we should close the client connection. */
            if (handler(c)) {
                modesFreeClient(c->fd);
                return;
            }
            /* Move what's left at the start of the buffer. */
            i += strlen(sep); /* The separator is part of the previous msg. */
            memmove(c->buf,c->buf+i,c->buflen-i);
            c->buflen -= i;
            c->buf[c->buflen] = '\0';
            /* Maybe there are more messages inside the buffer.
             * Start looping from the start again. */
            fullmsg = 1;
        }
        /* If our buffer is full discard it, this is some badly
         * formatted shit. */
        if (c->buflen == MODES_CLIENT_BUF_SIZE) {
            c->buflen = 0;
            /* If there is garbage, read more to discard it ASAP. */
            continue;
        }
        /* If no message was decoded process the next client, otherwise
         * read more data from the same client. */
        if (!fullmsg) break;
    }
}

/* Read data from clients. This function actually delegates a lower-level
 * function that depends on the kind of service (raw, http, ...). */
void modesReadFromClients(void) {
    int j;
    struct client *c;

    for (j = 0; j <= Modes.maxfd; j++) {
        if ((c = Modes.clients[j]) == NULL) continue;
        if (c->service == Modes.ris)
            modesReadFromClient(c,"\n",decodeHexMessage);
        else if (c->service == Modes.https)
            modesReadFromClient(c,"\r\n\r\n",handleHTTPRequest);
    }
}

/* This function is used when "net only" mode is enabled to know when there
 * is at least a new client to serve. Note that the dump1090 networking model
 * is extremely trivial and a function takes care of handling all the clients
 * that have something to serve, without a proper event library, so the
 * function here returns as long as there is a single client ready, or
 * when the specified timeout in milliesconds elapsed, without specifying to
 * the caller what client requires to be served. */
void modesWaitReadableClients(int timeout_ms) {
    struct timeval tv;
    fd_set fds;
    int j, maxfd = Modes.maxfd;

    FD_ZERO(&fds);

    /* Set client FDs */
    for (j = 0; j <= Modes.maxfd; j++) {
        if (Modes.clients[j]) FD_SET(j,&fds);
    }

    /* Set listening sockets to accept new clients ASAP. */
    for (j = 0; j < MODES_NET_SERVICES_NUM; j++) {
        int s = *modesNetServices[j].socket;
        FD_SET(s,&fds);
        if (s > maxfd) maxfd = s;
    }

    tv.tv_sec = timeout_ms/1000;
    tv.tv_usec = (timeout_ms%1000)*1000;
    /* We don't care why select returned here, timeout, error, or
     * FDs ready are all conditions for which we just return. */
    select(maxfd+1,&fds,NULL,NULL,&tv);
}

/* ============================ Terminal handling  ========================== */

/* Handle resizing terminal. */
void sigWinchCallback(int sig) {
    (void)sig;
    Modes.winch = 1;
}

static void sigExitCallback(int sig) {
    Modes.exit_signal = sig;
    Modes.exit = 1;
}

/* Get the number of rows after the terminal changes size. */
int getTermRows() {
    struct winsize w;
    ioctl(STDOUT_FILENO, TIOCGWINSZ, &w);
    return w.ws_row;
}

/* ================================ Main ==================================== */

void showHelp(void) {
    printf(
"--device-index <index>   Select RTL-SDR device (default: 0).\n"
"--source <rtl|uhd>       Select live receiver backend (default: rtl).\n"
"--uhd-args <args>        UHD device args, e.g. type=b200 or addr=192.168.10.2.\n"
"--channel <index>        UHD RX channel (default: 0).\n"
"--antenna <name>         UHD RX antenna, e.g. RX2.\n"
"--bandwidth <hz>         UHD analog RX bandwidth (default: device chooses).\n"
"--uhd-stats-interval <s> Print UHD RX health every N seconds (default: 10; 0 disables).\n"  // 命令行选项 
"--uhd-rx-scale <1..16> Scale UHD sc16 before u8 decoding (default: 1).\n"
"--tx-enable              Configure UHD TX and create its streamer.\n"
"--tx-channel <index>     UHD TX channel (default: 0).\n"
"--tx-antenna <name>      UHD TX antenna (default: device chooses).\n"
"--tx-rate <sps>          UHD TX rate (default: 2M; 4M with --tx-console).\n"
"--tx-freq <hz>           UHD TX center frequency (default: 1090000000).\n"
"--tx-bandwidth <hz>      UHD TX bandwidth (device; 5M with --tx-console).\n"
"--tx-gain <db>           UHD TX gain in dB (default: 0).\n"
"--tx-burst-samples <n>   Send one finite, zero-IQ TX burst of n samples.\n"
"                         Requires --tx-enable; omit to disable sending.\n"
"--tx-iq-file <path>      Use signed iq8s FILE_IQ as the finite TX payload.\n"
"                         Does not enable TX or start a burst by itself.\n"
"--tx-console             Start continuous RX plus interactive ADS-B TX.\n"
"                         Implies --tx-enable; cannot use --interactive.\n"
"--tx-repeat <n>          Repeat each generated waveform n times (default: 100).\n"
"--tx-test-duration <s>   Repeat finite TX Bursts for 1..3600 seconds per input.\n"
"                         Reports live RX/CRC counts; enter 'stop' to end early.\n"
"--tx-iq-dir <path>       Save generated iq8s files here (default: tx_iq).\n"
"--gain <db>              Set gain (default: max gain. Use -100 for auto-gain).\n"
"--enable-agc             Enable the Automatic Gain Control (default: off).\n"
"--freq <hz>              Set frequency (default: 1090 Mhz).\n"
"--ppm <error>            Set RTL-SDR frequency correction in ppm (default: 0).\n"
"--ifile <filename>       Read data from file (use '-' for stdin).\n"
"--loop                   With --ifile, read the same file in a loop.\n"
"--interactive            Interactive mode refreshing data on screen.\n"
"--interactive-rows <num> Max number of rows in interactive mode (default: 15).\n"
"--interactive-ttl <sec>  Remove from list if idle for <sec> (default: 60).\n"
"--raw                    Show only messages hex values.\n"
"--net                    Enable networking.\n"
"--net-only               Enable just networking, no SDR device or file used.\n"
"--net-ro-port <port>     TCP listening port for raw output (default: 30002).\n"
"--net-ri-port <port>     TCP listening port for raw input (default: 30001).\n"
"--net-http-port <port>   HTTP server port (default: 8080).\n"
"--net-sbs-port <port>    TCP listening port for BaseStation format output (default: 30003).\n"
"--no-fix                 Disable single-bits error correction using CRC.\n"
"--no-crc-check           Disable messages with broken CRC (discouraged).\n"
"--aggressive             More CPU for more messages (two bits fixes, ...).\n"
"--stats                  With --ifile print stats at exit. No other output.\n"
"--onlyaddr               Show only ICAO addresses (testing purposes).\n"
"--metric                 Use metric units (meters, km/h, ...).\n"
"--snip <level>           Strip IQ file removing samples < level.\n"
"--debug <flags>          Debug mode (verbose), see README for details.\n"
"--help                   Show this help.\n"
"\n"
"Debug mode flags: d = Log frames decoded with errors\n"
"                  D = Log frames decoded with zero errors\n"
"                  c = Log frames with bad CRC\n"
"                  C = Log frames with good CRC\n"
"                  p = Log frames with bad preamble\n"
"                  n = Log network debugging info\n"
"                  j = Log frames to frames.js, loadable by debug.html.\n"
    );
}

/* This function is called a few times every second by main in order to
 * perform tasks we need to do continuously, like accepting new clients
 * from the net, refreshing the screen in interactive mode, and so forth. */
void backgroundTasks(void) {
    if (Modes.winch) {
        Modes.winch = 0;
        Modes.interactive_rows = getTermRows();
        if (Modes.interactive) interactiveShowData();
    }

    if (Modes.net) {
        modesAcceptClients();
        modesReadFromClients();
    }
    interactiveRemoveStaleAircrafts();

    /* Refresh screen when in interactive mode. */
    if (Modes.interactive &&
        (mstime() - Modes.interactive_last_update) >
        MODES_INTERACTIVE_REFRESH_TIME)
    {
        interactiveShowData();
        Modes.interactive_last_update = mstime();
    }
}

static size_t parsePositiveSize(const char *option, const char *value) {
    unsigned long long parsed;
    char *end = NULL;

    errno = 0;
    parsed = strtoull(value, &end, 10);
    if (value[0] == '-' || value[0] == '\0' || *end != '\0' || errno != 0 ||
        parsed == 0 || parsed > SIZE_MAX) {
        terminalPrint(stderr, TERM_RED, "[ERROR] %s requires a positive sample count.\n", option);
        exit(1);
    }
    return (size_t)parsed;
}

static void modesCleanup(void) {
    int j;

    if (!Modes.lifecycle_initialized ||
        !modesLifecycleClaimCleanup(&Modes.lifecycle)) return;

    if (Modes.dev != NULL) {
        rtlsdr_close(Modes.dev);
        Modes.dev = NULL;
    }
    if (Modes.rx_metadata != NULL)
        uhd_rx_metadata_free(&Modes.rx_metadata);
    if (Modes.tx_metadata != NULL)
        uhd_tx_metadata_free(&Modes.tx_metadata);
    if (Modes.tx_sob_metadata != NULL)
        uhd_tx_metadata_free(&Modes.tx_sob_metadata);
    if (Modes.tx_eob_metadata != NULL)
        uhd_tx_metadata_free(&Modes.tx_eob_metadata);
    if (Modes.tx_async_metadata != NULL)
        uhd_async_metadata_free(&Modes.tx_async_metadata);
    if (Modes.rx_streamer != NULL)
        uhd_rx_streamer_free(&Modes.rx_streamer);
    if (Modes.tx_streamer != NULL)
        uhd_tx_streamer_free(&Modes.tx_streamer);
    if (Modes.usrp != NULL)
        uhd_usrp_free(&Modes.usrp);

    for (j = 0; j <= Modes.maxfd; j++) {
        if (Modes.clients[j] != NULL) {
            close(j);
            free(Modes.clients[j]);
            Modes.clients[j] = NULL;
        }
    }
    for (j = 0; j < MODES_NET_SERVICES_NUM; j++) {
        int *socket = modesNetServices[j].socket;
        if (*socket >= 0) {
            close(*socket);
            *socket = -1;
        }
    }
    if (Modes.fd >= 0 && Modes.fd != STDIN_FILENO) {
        close(Modes.fd);
        Modes.fd = -1;
    }

    free(Modes.data);
    free(Modes.magnitude);
    free(Modes.maglut);
    free(Modes.icao_cache);
    while (Modes.aircrafts != NULL) {
        struct aircraft *next = Modes.aircrafts->next;
        free(Modes.aircrafts);
        Modes.aircrafts = next;
    }
    free(Modes.filename);
    free(Modes.uhd_antenna);
    free(Modes.tx_antenna);
    if (Modes.tx_queue_initialized) {
        txTaskQueueDestroy(&Modes.tx_queue);
        Modes.tx_queue_initialized = 0;
    }
    txIqBufferFree(&Modes.tx_iq_buffer);
    free(Modes.tx_iq_filename);
    free(Modes.tx_iq_dir);
    free(Modes.uhd_args);
    if (Modes.data_sync_initialized) {
        pthread_cond_destroy(&Modes.data_cond);
        pthread_mutex_destroy(&Modes.data_mutex);
        Modes.data_sync_initialized = 0;
    }
    modesLifecycleDestroy(&Modes.lifecycle);
    Modes.lifecycle_initialized = 0;
}

static void reportLifecycleSummary(void) {
    struct modesLifecycleSnapshot snapshot;
    const char *tx_status;

    modesLifecycleSnapshot(&Modes.lifecycle, &snapshot);
    terminalPrint(stderr, TERM_GRAY, "Shutdown reason: %s\n",
        modesShutdownReasonName(snapshot.reason));
    terminalPrint(stderr, TERM_GRAY, "RX thread status: %s\n",
        modesThreadStatusName(snapshot.rx_status));
    if (!Modes.tx_enabled)
        tx_status = "disabled";
    else if (!Modes.tx_console_enabled && Modes.tx_burst_samples == 0)
        tx_status = "not-started (configuration-only)";
    else
        tx_status = modesThreadStatusName(snapshot.tx_status);
    terminalPrint(stderr, TERM_GRAY, "TX thread status: %s\n", tx_status);

    if (Modes.tx_enabled && !Modes.tx_console_enabled &&
        Modes.tx_burst_samples == 0) {
        terminalPrint(stderr, TERM_GRAY,
            "TX idle summary: enabled=yes streamer=%s worker=not-started "
            "requested-samples=0 sent-samples=0\n",
            Modes.tx_streamer != NULL ? "created" : "not-created");
    }
    if (Modes.input_type == MODES_INPUT_UHD && Modes.filename == NULL) {
        terminalPrint(stderr, TERM_GRAY,
            "RX summary: backend=uhd samples=%llu overflows=%llu "
            "timeouts=%llu dropped-blocks=%llu usable=%lld\n",
            (unsigned long long)Modes.rx_stats.samples,
            (unsigned long long)Modes.rx_stats.overflows,
            (unsigned long long)Modes.rx_stats.timeouts,
            (unsigned long long)Modes.rx_stats.dropped_blocks,
            Modes.stat_goodcrc + Modes.stat_fixed);
    } else if (Modes.filename != NULL) {
        terminalPrint(stderr, TERM_GRAY, "RX summary: backend=file usable=%lld\n",
            Modes.stat_goodcrc + Modes.stat_fixed);
    } else {
        terminalPrint(stderr, TERM_GRAY, "RX summary: backend=%s usable=%lld\n",
            Modes.net_only ? "net-only" : "rtl",
            Modes.stat_goodcrc + Modes.stat_fixed);
    }
    if (Modes.tx_stats_valid) {
        reportUHDTXStats(&Modes.tx_stats);
        reportUHDTXAsyncStats(&Modes.tx_stats);
    }
    if (Modes.tx_console_enabled) {
        terminalPrint(stderr, TERM_GRAY,
            "TX interactive summary: completed-tasks=%llu pending-tasks=%zu "
            "IQ-directory=%s\n",
            (unsigned long long)Modes.tx_tasks_completed,
            txTaskQueueDepth(&Modes.tx_queue), Modes.tx_iq_dir);
    }
}

static int shutdownReasonIsError(enum modesShutdownReason reason) {
    return reason == MODES_SHUTDOWN_INIT_ERROR ||
        reason == MODES_SHUTDOWN_RX_THREAD_CREATE_ERROR ||
        reason == MODES_SHUTDOWN_TX_THREAD_CREATE_ERROR ||
        reason == MODES_SHUTDOWN_RX_ERROR ||
        reason == MODES_SHUTDOWN_TX_ERROR;
}

int main(int argc, char **argv) {
    int j;
    int exit_status = 0;
    int tx_task_queued = 0;
    int rx_ready = 0;
    int tx_rate_explicit = 0;
    int tx_bandwidth_explicit = 0;

    /* Set sane defaults. */
    modesInitConfig();

    /* Parse the command line options */
    for (j = 1; j < argc; j++) {
        int more = j+1 < argc; /* There are more arguments. */

        if (!strcmp(argv[j],"--source") && more) {
            char *source = argv[++j];
            if (!strcmp(source, "rtl")) {
                Modes.input_type = MODES_INPUT_RTLSDR;
            } else if (!strcmp(source, "uhd")) {
                Modes.input_type = MODES_INPUT_UHD;
            } else {
                terminalPrint(stderr, TERM_RED, "[ERROR] Unknown input source '%s'.\n", source);
                exit(1);
            }
        } else if (!strcmp(argv[j],"--uhd-args") && more) {
            free(Modes.uhd_args);
            Modes.uhd_args = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--channel") && more) {
            Modes.uhd_channel = strtoull(argv[++j], NULL, 10);
        } else if (!strcmp(argv[j],"--antenna") && more) {
            free(Modes.uhd_antenna);
            Modes.uhd_antenna = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--bandwidth") && more) {
            Modes.uhd_bandwidth = strtod(argv[++j], NULL);
        } else if (!strcmp(argv[j],"--uhd-stats-interval") && more) {
            Modes.uhd_stats_interval = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--uhd-rx-scale") && more) {
            size_t scale = parsePositiveSize("--uhd-rx-scale", argv[++j]);
            if (scale > 16) {
                terminalPrint(stderr, TERM_RED,
                    "[ERROR] --uhd-rx-scale must be 1..16.\n");
                exit(1);
            }
            Modes.uhd_rx_scale = (unsigned int)scale;
        } else if (!strcmp(argv[j],"--tx-enable")) {
            Modes.tx_enabled = 1;
        } else if (!strcmp(argv[j],"--tx-channel") && more) {
            Modes.tx_channel = strtoull(argv[++j], NULL, 10);
        } else if (!strcmp(argv[j],"--tx-antenna") && more) {
            free(Modes.tx_antenna);
            Modes.tx_antenna = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--tx-rate") && more) {
            Modes.tx_rate = strtod(argv[++j], NULL);
            tx_rate_explicit = 1;
        } else if (!strcmp(argv[j],"--tx-freq") && more) {
            Modes.tx_freq = strtod(argv[++j], NULL);
        } else if (!strcmp(argv[j],"--tx-bandwidth") && more) {
            Modes.tx_bandwidth = strtod(argv[++j], NULL);
            tx_bandwidth_explicit = 1;
        } else if (!strcmp(argv[j],"--tx-gain") && more) {
            Modes.tx_gain = strtod(argv[++j], NULL);
        } else if (!strcmp(argv[j],"--tx-burst-samples") && more) {
            j++;
            Modes.tx_burst_samples = parsePositiveSize(
                "--tx-burst-samples", argv[j]);
        } else if (!strcmp(argv[j],"--tx-iq-file") && more) {
            free(Modes.tx_iq_filename);
            Modes.tx_iq_filename = strdup(argv[++j]);
            Modes.tx_source = TX_SOURCE_FILE;
        } else if (!strcmp(argv[j],"--tx-console")) {
            Modes.tx_console_enabled = 1;
            Modes.tx_enabled = 1;
        } else if (!strcmp(argv[j],"--tx-repeat") && more) {
            size_t repeat = parsePositiveSize("--tx-repeat", argv[++j]);
            if (repeat > UINT_MAX) {
                terminalPrint(stderr, TERM_RED, "[ERROR] --tx-repeat is too large.\n");
                exit(1);
            }
            Modes.tx_repeat = (unsigned int)repeat;
        } else if (!strcmp(argv[j],"--tx-test-duration") && more) {
            size_t duration = parsePositiveSize("--tx-test-duration", argv[++j]);
            if (duration > MODES_TX_TEST_MAX_SECONDS) {
                terminalPrint(stderr, TERM_RED,
                    "[ERROR] --tx-test-duration must be 1..%d seconds.\n",
                    MODES_TX_TEST_MAX_SECONDS);
                exit(1);
            }
            Modes.tx_test_duration = (unsigned int)duration;
        } else if (!strcmp(argv[j],"--tx-iq-dir") && more) {
            free(Modes.tx_iq_dir);
            Modes.tx_iq_dir = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--device-index") && more) {
            Modes.dev_index = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--gain") && more) {
            Modes.gain = atof(argv[++j])*10; /* Gain is in tens of DBs */
        } else if (!strcmp(argv[j],"--enable-agc")) {
            Modes.enable_agc++;
        } else if (!strcmp(argv[j],"--freq") && more) {
            Modes.freq = strtoll(argv[++j],NULL,10);
        } else if (!strcmp(argv[j],"--ppm") && more) {
            Modes.ppm_error = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--ifile") && more) {
            Modes.filename = strdup(argv[++j]);
        } else if (!strcmp(argv[j],"--loop")) {
            Modes.loop = 1;
        } else if (!strcmp(argv[j],"--no-fix")) {
            Modes.fix_errors = 0;
        } else if (!strcmp(argv[j],"--no-crc-check")) {
            Modes.check_crc = 0;
        } else if (!strcmp(argv[j],"--raw")) {
            Modes.raw = 1;
        } else if (!strcmp(argv[j],"--net")) {
            Modes.net = 1;
        } else if (!strcmp(argv[j],"--net-only")) {
            Modes.net = 1;
            Modes.net_only = 1;
        } else if (!strcmp(argv[j],"--net-ro-port") && more) {
            modesNetServices[MODES_NET_SERVICE_RAWO].port = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--net-ri-port") && more) {
            modesNetServices[MODES_NET_SERVICE_RAWI].port = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--net-http-port") && more) {
            modesNetServices[MODES_NET_SERVICE_HTTP].port = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--net-sbs-port") && more) {
            modesNetServices[MODES_NET_SERVICE_SBS].port = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--onlyaddr")) {
            Modes.onlyaddr = 1;
        } else if (!strcmp(argv[j],"--metric")) {
            Modes.metric = 1;
        } else if (!strcmp(argv[j],"--aggressive")) {
            Modes.aggressive++;
        } else if (!strcmp(argv[j],"--interactive")) {
            Modes.interactive = 1;
        } else if (!strcmp(argv[j],"--interactive-rows")) {
            Modes.interactive_rows = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--interactive-ttl")) {
            Modes.interactive_ttl = atoi(argv[++j]);
        } else if (!strcmp(argv[j],"--debug") && more) {
            char *f = argv[++j];
            while(*f) {
                switch(*f) {
                case 'D': Modes.debug |= MODES_DEBUG_DEMOD; break;
                case 'd': Modes.debug |= MODES_DEBUG_DEMODERR; break;
                case 'C': Modes.debug |= MODES_DEBUG_GOODCRC; break;
                case 'c': Modes.debug |= MODES_DEBUG_BADCRC; break;
                case 'p': Modes.debug |= MODES_DEBUG_NOPREAMBLE; break;
                case 'n': Modes.debug |= MODES_DEBUG_NET; break;
                case 'j': Modes.debug |= MODES_DEBUG_JS; break;
                default:
                    terminalPrint(stderr, TERM_RED, "[ERROR] Unknown debugging flag: %c\n", *f);
                    exit(1);
                    break;
                }
                f++;
            }
        } else if (!strcmp(argv[j],"--stats")) {
            Modes.stats = 1;
        } else if (!strcmp(argv[j],"--snip") && more) {
            snipMode(atoi(argv[++j]));
            exit(0);
        } else if (!strcmp(argv[j],"--help")) {
            showHelp();
            exit(0);
        } else {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] Unknown or not enough arguments for option '%s'.\n\n",
                argv[j]);
            showHelp();
            exit(1);
        }
    }

    if (Modes.tx_burst_samples > 0 && !Modes.tx_enabled) {
        terminalPrint(stderr, TERM_RED, "[ERROR] --tx-burst-samples requires --tx-enable.\n");
        exit(1);
    }
    if (Modes.tx_test_duration > 0 && !Modes.tx_console_enabled) {
        terminalPrint(stderr, TERM_RED,
            "[ERROR] --tx-test-duration requires --tx-console.\n");
        exit(1);
    }

    if (Modes.tx_console_enabled) {
        double ratio;
        double nearest;

        if (!tx_rate_explicit) Modes.tx_rate = 4000000.0;
        if (!tx_bandwidth_explicit) Modes.tx_bandwidth = 5000000.0;
        if (Modes.tx_burst_samples > 0 ||
            Modes.tx_source == TX_SOURCE_FILE) {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] --tx-console cannot be combined with --tx-burst-samples "
                "or --tx-iq-file.\n");
            exit(1);
        }
        if (Modes.interactive) {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] --tx-console cannot be combined with the screen-refreshing "
                "--interactive aircraft view.\n");
            exit(1);
        }
        ratio = Modes.tx_rate / 2000000.0;
        nearest = floor(ratio + 0.5);
        if (Modes.tx_rate <= 0 || nearest < 1 || nearest > 16 ||
            fabs(ratio - nearest) > 1e-9) {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] Interactive TX rate must be an integer multiple of "
                "2000000 S/s (1x..16x).\n");
            exit(1);
        }
    }

    if (Modes.tx_enabled && (Modes.input_type != MODES_INPUT_UHD ||
        Modes.filename != NULL || Modes.net_only)) {
        terminalPrint(stderr, TERM_RED,
            "[ERROR] --tx-enable requires live UHD mode (--source uhd without "
            "--ifile or --net-only).\n");
        exit(1);
    }

    /* Setup signal handlers before starting any device or worker. The
     * exit handler only stores sig_atomic_t values. */
    if (Modes.interactive == 1) signal(SIGWINCH, sigWinchCallback);

    modesInit();
    signal(SIGINT, sigExitCallback);
    signal(SIGTERM, sigExitCallback);

    if (Modes.tx_source == TX_SOURCE_FILE) {
        char error[256];
        enum txIqStatus status = txIqLoadIq8sFile(Modes.tx_iq_filename,
            &Modes.tx_iq_buffer, error, sizeof(error));

        if (status != TX_IQ_OK) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Loading TX IQ file failed: %s\n", error);
            requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
            goto shutdown;
        }
        if (Modes.tx_burst_samples > 0 &&
            Modes.tx_burst_samples != Modes.tx_iq_buffer.sample_count) {
            terminalPrint(stderr, TERM_RED,
                "[ERROR] --tx-burst-samples (%zu) must match FILE_IQ samples "
                "(%zu).\n", Modes.tx_burst_samples,
                Modes.tx_iq_buffer.sample_count);
            requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
            goto shutdown;
        }
        terminalPrint(stderr, TERM_CYAN, "TX FILE_IQ loaded: samples=%zu; %s.\n",
            Modes.tx_iq_buffer.sample_count, Modes.tx_burst_samples > 0
                ? "finite UHD burst armed" : "no TX burst requested");
    }

    if (Modes.net_only) {
        terminalPrint(stderr, TERM_CYAN, "Net-only mode, no SDR device or file open.\n");
    } else if (Modes.filename == NULL) {
        if (Modes.input_type == MODES_INPUT_UHD) {
            terminalPrint(stderr, TERM_CYAN,
                "\n----- Device initialization -----\n");
            if (modesInitUHD() != 0) {
                requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
                goto shutdown;
            }
        } else {
            modesInitRTLSDR();
        }
    } else if (Modes.filename[0] == "-"[0] &&
        Modes.filename[1] == "\0"[0]) {
        Modes.fd = STDIN_FILENO;
    } else if ((Modes.fd = open(Modes.filename, O_RDONLY)) == -1) {
        terminalPrint(stderr, TERM_RED, "[ERROR] Opening data file: %s\n",
            strerror(errno));
        requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
        goto shutdown;
    }
    if (Modes.tx_enabled &&
        (Modes.tx_burst_samples > 0 || Modes.tx_console_enabled)) {
        int error = txTaskQueueInit(&Modes.tx_queue);
        if (error != 0) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Initializing TX queue failed: %s\n",
                strerror(error));
            requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
            goto shutdown;
        }
        Modes.tx_queue_initialized = 1;
    }
    if (Modes.tx_console_enabled) {
        char error[256];
        unsigned int interpolation =
            (unsigned int)llround(Modes.tx_rate / 2000000.0);

        if (!interactiveTxInit(&Modes.tx_console, Modes.tx_iq_dir,
            interpolation, Modes.tx_repeat, error, sizeof(error))) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Initializing interactive TX failed: %s\n", error);
            requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
            goto shutdown;
        }
        Modes.tx_console_initialized = 1;
        interactiveTxSetContinuousTest(&Modes.tx_console,
            Modes.tx_test_duration > 0);
        terminalPrint(stderr, TERM_CYAN,
            "ADS-B TX console armed: interpolation=%u repeat=%u "
            "test-duration=%u s IQ-dir=%s\n",
            interpolation, Modes.tx_repeat, Modes.tx_test_duration,
            Modes.tx_iq_dir);
    }

    if (Modes.net && modesInitNet() != 0) {
        requestShutdown(MODES_SHUTDOWN_INIT_ERROR);
        goto shutdown;
    }

    while (Modes.net_only && !shutdownRequested()) {
        processPendingSignal();
        if (shutdownRequested()) break;
        backgroundTasks();
        modesWaitReadableClients(100);
    }
    if (Modes.net_only) goto shutdown;

    processPendingSignal();
    if (shutdownRequested()) goto shutdown;
    {
        int error = pthread_create(
            &Modes.reader_thread, NULL, readerThreadEntryPoint, NULL);
        if (error != 0) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Creating reader thread failed: %s\n",
                strerror(error));
            requestShutdown(MODES_SHUTDOWN_RX_THREAD_CREATE_ERROR);
            goto shutdown;
        }
        modesLifecycleSetThreadStarted(&Modes.lifecycle, MODES_THREAD_RX);
    }

    /* Configuration-only TX intentionally creates no worker. */
    processPendingSignal();
    if (!shutdownRequested() && Modes.tx_enabled &&
        (Modes.tx_burst_samples > 0 || Modes.tx_console_enabled)) {
        int error = pthread_create(
            &Modes.tx_thread, NULL, txThreadEntryPoint, NULL);
        if (error != 0) {
            terminalPrint(stderr, TERM_RED, "[ERROR] Creating TX thread failed: %s\n",
                strerror(error));
            requestShutdown(MODES_SHUTDOWN_TX_THREAD_CREATE_ERROR);
            goto shutdown;
        }
        Modes.tx_thread_started = 1;
        modesLifecycleSetThreadStarted(&Modes.lifecycle, MODES_THREAD_TX);
    }

    pthread_mutex_lock(&Modes.data_mutex);
    while (1) {
        while (!Modes.data_ready && !shutdownRequested()) {
            struct timespec deadline;
            decoderWaitDeadline(&deadline);
            pthread_cond_timedwait(&Modes.data_cond, &Modes.data_mutex,
                &deadline);
            if (Modes.exit || Modes.tx_console.started) {
                pthread_mutex_unlock(&Modes.data_mutex);
                processPendingSignal();
                maybeShowRxTestProgress();
                maybeShowRxGroup(0);
                processInteractiveTxInput();
                pthread_mutex_lock(&Modes.data_mutex);
            }
        }
        if (shutdownRequested() && !Modes.data_ready) break;
        if (!Modes.data_ready) continue;
        computeMagnitudeVector();
        captureRxBlockLevels();
        Modes.data_ready = 0;
        pthread_cond_signal(&Modes.data_cond);

        pthread_mutex_unlock(&Modes.data_mutex);
        /* A complete RX block proves continuous streaming is active. Only
         * then expose the prompt or queue a legacy one-shot burst. */
        if (!rx_ready) {
            rx_ready = 1;
            if (Modes.tx_console_enabled)
                interactiveTxStart(&Modes.tx_console);
            if (Modes.tx_thread_started && Modes.tx_burst_samples > 0 &&
                !tx_task_queued) {
                int queued;

                if (Modes.tx_source == TX_SOURCE_FILE)
                    queued = txTaskQueuePushFile(&Modes.tx_queue, 1,
                        &Modes.tx_iq_buffer, "finite FILE_IQ burst",
                        Modes.tx_iq_filename);
                else
                    queued = txTaskQueuePushZero(&Modes.tx_queue, 1,
                        Modes.tx_burst_samples, "finite zero-IQ burst");
                if (!queued && !shutdownRequested()) {
                    terminalPrint(stderr, TERM_RED, "[ERROR] Queueing TX burst failed.\n");
                    requestShutdown(MODES_SHUTDOWN_TX_ERROR);
                }
                tx_task_queued = 1;
            }
        }
        detectModeS(Modes.magnitude, Modes.data_len / 2);
        maybeShowRxTestProgress();
        maybeShowRxGroup(0);
        processInteractiveTxInput();
        backgroundTasks();
        processPendingSignal();
        pthread_mutex_lock(&Modes.data_mutex);
        if (shutdownRequested()) break;
    }
    pthread_mutex_unlock(&Modes.data_mutex);

shutdown:
    processPendingSignal();
    if (!shutdownRequested()) requestShutdown(MODES_SHUTDOWN_NORMAL);
    wakeDecoder();
    if (Modes.dev != NULL &&
        modesLifecycleClaimJoin(&Modes.lifecycle, MODES_THREAD_RX)) {
        rtlsdr_cancel_async(Modes.dev);
        if (pthread_join(Modes.reader_thread, NULL) != 0) exit_status = 1;
    } else if (modesLifecycleClaimJoin(
        &Modes.lifecycle, MODES_THREAD_RX)) {
        if (pthread_join(Modes.reader_thread, NULL) != 0) exit_status = 1;
    }
    if (modesLifecycleClaimJoin(&Modes.lifecycle, MODES_THREAD_TX)) {
        if (pthread_join(Modes.tx_thread, NULL) != 0) exit_status = 1;
    }
    if (Modes.tx_console_enabled) maybeShowRxGroup(1);

    if (Modes.filename == NULL && Modes.input_type == MODES_INPUT_UHD &&
        Modes.rx_stats.started_at != 0) {
        terminalPrint(stderr, TERM_GRAY,
            "UHD decode summary: valid-preambles=%lld demodulated=%lld "
            "good-crc=%lld corrected=%lld usable=%lld\n",
            Modes.stat_valid_preamble, Modes.stat_demodulated,
            Modes.stat_goodcrc, Modes.stat_fixed,
            Modes.stat_goodcrc + Modes.stat_fixed);
    }

    if (Modes.stats && Modes.filename) {
        terminalPrint(stdout, TERM_GRAY, "%lld valid preambles\n", Modes.stat_valid_preamble);
        terminalPrint(stdout, TERM_GRAY, "%lld demodulated again after phase correction\n",
            Modes.stat_out_of_phase);
        terminalPrint(stdout, TERM_GRAY, "%lld demodulated with zero errors\n",
            Modes.stat_demodulated);
        terminalPrint(stdout, TERM_GRAY, "%lld with good crc\n", Modes.stat_goodcrc);
        terminalPrint(stdout, TERM_GRAY, "%lld with bad crc\n", Modes.stat_badcrc);
        terminalPrint(stdout, TERM_GRAY, "%lld errors corrected\n", Modes.stat_fixed);
        terminalPrint(stdout, TERM_GRAY, "%lld single bit errors\n", Modes.stat_single_bit_fix);
        terminalPrint(stdout, TERM_GRAY, "%lld two bits errors\n", Modes.stat_two_bits_fix);
        terminalPrint(stdout, TERM_GRAY, "%lld total usable messages\n",
            Modes.stat_goodcrc + Modes.stat_fixed);
    }

    {
        struct modesLifecycleSnapshot snapshot;
        reportLifecycleSummary();
        modesLifecycleSnapshot(&Modes.lifecycle, &snapshot);
        if (shutdownReasonIsError(snapshot.reason) ||
            Modes.uhd_reader_error || Modes.uhd_tx_error)
            exit_status = 1;
    }
    modesCleanup();
    return exit_status;
}
