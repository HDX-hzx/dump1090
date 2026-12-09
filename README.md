Dump1090 README
===

Dump 1090 is a Mode S decoder specifically designed for RTLSDR devices.

The main features are:

* Robust decoding of weak messages, with Dump1090 many users observed
  improved range compared to other popular decoders.
* Network support: TCP30003 stream (MSG5...), Raw packets, HTTP.
* Embedded HTTP server that displays the currently detected aircrafts on
  Google Map.
* Single bit errors correction using the 24 bit CRC.
* Ability to decode DF11, DF17 messages.
* Ability to decode DF formats like DF0, DF4, DF5, DF16, DF20 and DF21
  where the checksum is xored with the ICAO address by brute forcing the
  checksum field using recently seen ICAO addresses.
* Decode raw IQ samples from file (using --ifile command line switch).
* Interactive command-line-interface mode where aircrafts currently detected
  are shown as a list refreshing as more data arrives.
* CPR coordinates decoding and track calculation from velocity.
* Surface position decoding for aircraft on the ground (taxiing, etc.).
* TCP server streaming and receiving raw data to/from connected clients
  (using --net).

While from time to time I still add / fix stuff in my fork, I target
minimalism of the implementation. However there is a
[much more feature complete fork](https://github.com/MalcolmRobb/dump1090)
available, developed by MalcolmRobb.

Installation
---

Type "make".

Normal usage
---

To capture traffic directly from your RTL device and show the captured traffic
on standard output, just run the program without options at all:

    ./dump1090

To just output hexadecimal messages:

    ./dump1090 --raw

To run the program in interactive mode:

    ./dump1090 --interactive

To run the program in interactive mode, with networking support, and connect
with your browser to http://localhost:8080 to see live traffic:

    ./dump1090 --interactive --net

In interactive mode it is possible to have a less information dense but more
"arcade style" output, where the screen is refreshed every second displaying
all the recently seen aircrafts with some additional information such as
altitude and flight number, extracted from the received Mode S packets.

Using a USRP via UHD
---

For a B210-class receiver, connect the 1090 MHz receive antenna to RX2 and
verify that UHD sees the device and that it is operating over USB 3:

    uhd_find_devices
    uhd_usrp_probe
    lsusb -t

With one USRP connected, let UHD auto-discover it. This also avoids discovery
problems seen on some B210-compatible devices when a serial filter is used:

    ./dump1090 --source uhd --channel 0 --antenna RX2 --bandwidth 2000000 --gain 60 --uhd-stats-interval 10 --interactive --net

If multiple USRPs are connected, add a device selector such as:

    --uhd-args "type=b200,serial=WUVVMLB"

The startup line reports the actual antenna, sample rate, center frequency,
bandwidth, and gain selected by UHD. A healthy stream stays near 2.000 MS/s
and reports all three counters as zero:

    UHD RX stats: ... rate=2.000 MS/s overflows=0 timeouts=0 dropped-blocks=0

First confirm native, uncorrected ADS-B reception. With CRC checking left at
its default, every line printed by this command passed CRC without bit repair:

    timeout --signal=INT --kill-after=5s 120s ./dump1090 --source uhd --channel 0 --antenna RX2 --bandwidth 2000000 --gain 60 --uhd-stats-interval 10 --raw --no-fix

For a 30-minute receive-only validation, use:

    timeout --signal=INT --kill-after=5s 1800s ./dump1090 --source uhd --channel 0 --antenna RX2 --bandwidth 2000000 --gain 60 --uhd-stats-interval 30 --raw --net > rx-soak.raw 2> rx-soak.log

A timeout exit status of 124 is expected when the requested duration expires;
both the final `UHD RX summary` and `UHD decode summary` lines are acceptance
results. Require a rate near 2.000 MS/s, zero overflows/timeouts/dropped blocks,
and nonzero good-CRC or usable messages. If discovery with
`--uhd-args` fails, run `uhd_usrp_probe` without arguments once to initialize
the device FPGA, then retry without `--uhd-args`. Start around 40 dB gain and
adjust it in 5--10 dB steps only after the zero-overflow test, based on native
good-CRC message rate and front-end saturation. The LibreSDR_B220mini used for
the 2026-10-19 acceptance needed 60 dB; at 40 dB its transport was healthy but
it decoded no valid messages. This receive test does not create or enable a TX
stream.

Interactive ADS-B TX/RX hardware loopback
---

Use `--tx-console` for the continuous receive plus interactive transmit
workflow. It implies `--tx-enable`, creates one shared USRP handle, starts the
RX streamer/thread first, and keeps one independent TX worker waiting on a
FIFO. The prompt is displayed only after the first complete RX block arrives.

Use this mode only with a conducted loopback from channel 1 `TX/RX` to channel
1 `RX2` through suitable attenuation, with no antenna connected to the TX
port. The verified LibreSDR_B220mini command is:

    ./dump1090 --source uhd --uhd-args type=b200 \
        --channel 1 --antenna RX2 --bandwidth 2000000 --gain 50 \
        --uhd-stats-interval 2 \
        --tx-console --tx-channel 1 --tx-antenna TX/RX \
        --tx-rate 4000000 --tx-freq 1090000000 \
        --tx-bandwidth 5000000 --tx-gain 30 \
        --tx-repeat 100 --tx-iq-dir tx_iq

With the current channel-1 `TRXB -> 30 dB attenuator -> RXB` coaxial path,
add `--uhd-rx-scale 4` to this command. On 2026-12-07 this recovered 54 Even
and 56 Odd copies of the generated `ABCDEF` position pair, resolved
`12.34002 / 56.77999` degrees at 10000 ft, and kept zero RX overflow,
timeout, dropped block, and clipped component counts. Both UHD frequencies
read back as 1090 MHz. The raw run is saved in
`logs/usrp_interactive_loopback_scale4_2026-12-07.log`.

For B210's default UHD subdevice order `A:A A:B`, channel 0 is RF A and
channel 1 is RF B. The `TX/RX` antenna on RF A/B is `TRXA`/`TRXB`; the `RX2`
antenna is `RXA`/`RXB`. ACARS also selects UHD channels by numeric index.
ADS-B initialization now queries the actual UHD subdevice for each selected
channel and prints the selected antenna and physical port. An unrecognized
device, subdevice, or antenna is printed as `physical=unknown`.

`--tx-repeat 100` on the real UHD path appends 100 waveforms into one IQ
buffer and submits one finite TX burst. At the documented 4 MS/s setting,
100 position pairs occupy 102.4 ms (409600 samples), and 100 identification
frames occupy 50.4 ms (201600 samples). The TX LED is therefore brief; the
UHD TX sample/ACK and matched RX reports give better evidence of activity.

For a bounded continuous TX/RX test, add `--tx-test-duration 10` to the
interactive command above (and `--uhd-rx-scale 4` for the verified attenuated
coaxial path). After entering a message, the console sends that same generated
IQ waveform as a separate finite Burst at most once per second until ten
seconds elapse. Each Burst retains the `--tx-repeat` count, so the existing
one-shot behavior is unchanged when `--tx-test-duration` is omitted. The
allowed duration is 1..3600 seconds per entered message. Type `stop` during
the test to end it after the current Burst, or `quit` to shut down the program.
The RX thread continues running and the ICAO prompt returns after the final RX
report. TX Burst status includes sent samples, Burst ACKs, timeouts, and
underflows. The RX console prints the first copy of each matching frame with
its CRC result and decoded fields, then reports cumulative CRC-valid message,
CRC-failed candidate, and matching-copy counts every second. The final report
also compares matched copies with the copies expected from completed Bursts.
Duplicate receptions are counted instead of printed individually. A CRC-failed candidate
may be noise; it is never reported as a successfully received ADS-B frame.

On this B210-compatible device, `--uhd-args serial=WUVVMLB` alone was visible
to discovery but could not be opened; `type=b200` opened the unique attached
device successfully. With multiple devices, confirm the selector locally with
`uhd_usrp_probe --args ...` before transmitting.

At the prompt, enter a six-digit ICAO address and then choose:

- `1`: airborne position; enter latitude, longitude, and barometric altitude
  in 25-foot steps. The encoder generates even and odd DF17 CPR frames.
- `2`: identification; enter a 1--8 character callsign and category 0--7.
- `3`: raw DF17; enter a complete 28-hex-digit frame whose ICAO and CRC match.

In receive-only modes, `--raw` shows compact hexadecimal frames. The TX console
groups matching RX frames by submitted task and prints one decoded result per
task, including the Even and Odd position frames together. Repeated receptions
are counted rather than printed individually, including when `--raw` is present.
Each completed request prints the generated
frame, writes a numbered signed iq8s file under `--tx-iq-dir`, and transfers its in-memory sc16 waveform to
the persistent TX FIFO. RX remains active throughout input and transmission.
For airborne position messages, a consistent Even/Odd pair from the same ICAO
within 10 seconds yields latitude and longitude in degrees. Surface positions
need a nearby reference position before coordinates can be shown. After each
TX task finishes, the console prints `[RX valid ADS-B]` once if the expected
frame (or complete decoded Even/Odd position pair) was received. Partial
position pairs are marked `[RX partial ADS-B]`. The ICAO input prompt then
returns. Periodic UHD RX statistics
are suppressed in TX console mode so they do not interrupt typing; the final
summary is still printed at shutdown. Enter `quit` or press Ctrl+C for
coordinated shutdown.

If the console reports `[RX no matching ADS-B]`, the `TX samples accepted by
UHD` status means the host submitted all IQ samples; it does not establish that
the receiver decoded a matching RF frame. The console waits up to 1.5 seconds
after TX completion before reporting a missing or incomplete group. Its RX
diagnostics show valid preambles, good CRC frames, and other valid DF17 frames
observed during that task. They also show how many IQ blocks were processed,
the largest u8 component offset from the neutral value 127, and the number of
components at the conversion rails. `preambles=0` points toward the RF path,
port, frequency, or signal level; preambles without good CRC suggest a poor or
overloaded signal; other valid DF17 frames mean the decoder worked but did not
see the generated frame. A peak near 128 with many rail components suggests
clipping; a small peak can mean weak input, but should be compared with an
RX-only baseline. Verify the selected physical ports printed during
initialization. For deterministic local loopback, remove TX antennas and use
the attenuated coax connection described above. A pair of separate antennas
does not provide a guaranteed self-reception test.

The UHD `sc16` to decoder `u8` conversion normally uses scale 1, matching
the earlier behavior. With measured task peaks of only 1 or 2 u8 counts and
zero rail components, try `--uhd-rx-scale 4` while leaving the RF gain and TX
settings unchanged. This multiplies received digital IQ before conversion to
u8; it does not increase RF sensitivity or improve signal-to-noise ratio.
Check `digital-scale=4` in the UHD RX initialization line and compare the
new task diagnostics. If the peak approaches 128 or rail components appear,
lower the scale. Offline regression covers a weak position pair that fails at
scale 1 and decodes at scale 4; hardware success still depends on the RF path.
Preamble counts can also rise from background noise when gain or scale rises.
Compare the task peak and CRC counts with an RX-only baseline at the same
settings; CRC-valid frames from other ICAO addresses do not prove that the
local TX waveform reached the RX port. If the task peak stays at the background
level, check the physical TX/RX path before increasing gain again.
With separate antennas, gain 60 and scale 4 decoded unrelated traffic but did
not recover the local frame. A receive-only baseline at those settings showed
similar preamble activity. For antenna tests, confirm the TX RF output with an
independent RF measurement and compare the RX input against that baseline;
digital scaling cannot replace adequate signal level or RF signal quality.

The separate offline software loopback command displays 100 independent
tasks at roughly one second intervals, each with its own TX status and actual
IQ decoder output. A position task contains its Even and Odd frames in one
group. It never enables a USRP transmitter:

    make
    ./adsb_mock --groups 100 --interval-ms 1000

Enter the same ICAO, message type, and message fields as in the hardware
console. For example: `ABCDEF`, `1`, `12.34`, `56.78`, `10000` on successive
lines. After all groups, the ICAO prompt returns for another request. Use
`--groups 3` for a short check; `--drop-group 2` deliberately omits the second
software reception to exercise the no-match display. The mock delay does not
affect real UHD burst timing, and the hardware console's RX thread stays
active after its tasks complete.

The 2026-11-19 channel-1 acceptance sent two successive tasks (position and
identification): 611200 of 611200 requested samples were sent, with zero
partial sends/timeouts/underflows/sequence/time/API errors and two burst ACKs.
RX processed 136449480 samples at 2.000 MS/s with zero
overflows/timeouts/dropped blocks, and both RX and TX threads stopped cleanly
on SIGINT.


TX configuration, readback, and finite burst
---

TX is disabled by default. Normal RX commands do not configure TX and do not
create a TX streamer. To configure TX explicitly and print the values coerced
by UHD, use `--tx-enable` together with the independent TX options:

    ./dump1090 --source uhd --channel 0 --antenna RX2 --gain 60 \
        --tx-enable --tx-channel 0 --tx-antenna TX/RX \
        --tx-rate 2000000 --tx-freq 1090000000 \
        --tx-bandwidth 2000000 --tx-gain 0 --raw

`--tx-enable` alone remains configuration-only: it creates the TX streamer and
metadata and performs readback, but it does not start a TX thread. RX and TX
channel, antenna, rate/frequency, bandwidth, and gain remain separate.

The exit log reports `streamer=created`, `worker=not-started`, and explicit
`requested-samples=0 sent-samples=0` values for this TX-idle mode.

To send one finite burst, add an explicit sample count:

    ./dump1090 --source uhd --channel 0 --antenna RX2 --gain 60 \
        --tx-enable --tx-channel 0 --tx-antenna TX/RX \
        --tx-rate 2000000 --tx-freq 1090000000 \
        --tx-bandwidth 2000000 --tx-gain 0 \
        --tx-burst-samples 200000 --raw

The burst runs in an independent TX thread. That thread is the only caller of
`uhd_tx_streamer_send()` for its streamer. It marks the first accepted samples
as start-of-burst and closes every started burst with a zero-length
end-of-burst packet. Positive partial sends are retried from the unsent offset;
zero-sample returns are counted as timeouts. The burst aborts after three
consecutive one-second timeouts instead of waiting forever.

Without `--tx-iq-file`, the burst payload is zero-valued `sc16` IQ. It
validates the TX transport and burst lifecycle without implicitly generating a
test waveform. The TX thread also polls UHD 4.10 C API asynchronous
metadata without blocking the send path. After the zero-length end-of-burst it
waits for asynchronous events for at most 0.5 seconds. A missing burst ACK is
reported as a zero count, not treated as proof that RF transmission failed.
The final send summary reports requested and sent samples, positive partial
sends, and timeouts. A separate asynchronous summary reports underflows,
sequence errors, time errors, burst ACKs, unknown events, and UHD API errors.
A waveform source can later replace the zero-filled buffer without changing
streamer ownership.

RX continues normally after the TX summary; stop the receiver separately.

TX IQ sources, Mock Backend, and software loopback
---

The independent `tx_iq` module reads raw signed 8-bit IQ files laid out as
`I0,Q0,I1,Q1,...`. File size must be nonzero and even; one pair is one complex
sample. Each component is converted to `sc16` with `sc16 = iq8s * 256`, mapping
-128 to -32768 and 127 to 32512 without changing I/Q order or sample count.

The existing finite-burst worker now has two sources. `TX_SOURCE_ZERO` retains
the original worker-owned, zero-filled packet buffer. `TX_SOURCE_FILE` borrows
a caller-owned, read-only `txIqBuffer`; the caller must keep it unchanged and
allocated until the worker returns (or its thread is joined), then release it
with `txIqBufferFree()`. Both sources use the same SOB, partial-send retry,
three-timeout abort, zero-length EOB, and asynchronous-event state machine.

`--tx-iq-file PATH` selects and validates FILE_IQ but does not imply
`--tx-enable`, set a burst length, create a TX worker, or send anything. When
combined with live UHD mode, explicit `--tx-enable`, and
`--tx-burst-samples`, the file is submitted to the real UHD worker. The burst
sample count must exactly match the file's complex-sample count. The worker is
armed during startup but the task is queued only after RX has delivered its
first complete IQ block, preventing a short loopback vector from racing RX
startup.

For RF acceptance, interpolate the 2 MS/s vector by two and repeat it so
the AD9361 analog path sees a 4 MS/s waveform with two samples per PPM chip.
The RF timing remains unchanged and the longer finite burst avoids startup
transients:

    tools/prepare_loopback_iq.pl \
        ../ADSB-Out-master/Samples.iq8s \
        /tmp/dump1090-loopback-4msps.iq8s 2 100

Use this RF command only with a conducted loopback from `TX/RX` to `RX2`
through a suitable attenuator and with no antenna connected. Begin at minimum
gain and increase only as required. The LibreSDR_B220mini acceptance on
2026-10-30 used physical channel 1:

    timeout --signal=INT --kill-after=3s 5s ./dump1090 \
        --source uhd --channel 1 --antenna RX2 \
        --bandwidth 2000000 --gain 50 --uhd-stats-interval 1 \
        --tx-enable --tx-channel 1 --tx-antenna TX/RX \
        --tx-rate 4000000 --tx-freq 1090000000 \
        --tx-bandwidth 5000000 --tx-gain 30 \
        --tx-iq-file /tmp/dump1090-loopback-4msps.iq8s \
        --tx-burst-samples 409600 --raw --no-fix

The verified result recovered both expected messages repeatedly: 180 good CRC,
zero corrections, RX rate 2.000 MS/s, zero overflows/timeouts/dropped blocks,
peak sc16 component 4006 with zero clipping, all 409600 TX samples sent, one
burst ACK, and zero TX underflow/sequence/time/API errors. A timeout exit status
of 124 is expected because the receiver is stopped by the five-second wrapper.
Other physical cabling may require a different channel or gain. Acceptance
requires both expected good-CRC messages, zero corrections, and zero RX/TX
stream errors.

FILE_IQ is also submitted by the Mock Backend test without any hardware:

    ./test_tx_worker_iq

The mock records requested and accepted samples, partial sends, timeouts,
SOB/EOB, and every accepted IQ component. It compares the captured stream
byte-for-byte with the `tx_iq` sc16 buffer, including across partial sends.
The mock test path does not call `uhd_tx_streamer_send()`.

The separate offline decoder loopback uses
`u8 = clamp(sc16 / 256 + 127, 0, 255)` and invokes dump1090 with
`--ifile --no-fix`:

    ./test_tx_iq
    ./test_tx_iq_loopback ../ADSB-Out-master/Samples.iq8s ./dump1090

It expects `8DABCDEF5837703A064BB82E019E` and
`8DABCDEF58377416EFFAF73EF33E`, two good CRCs, and no CRC repair. If the vector
is absent, the test returns skip status 77 and does not claim success.

RX/TX shutdown lifecycle
---

RX and TX share one UHD USRP handle but own separate streamers, metadata,
worker state, buffers, and statistics. SIGINT and SIGTERM only set
`sig_atomic_t` flags; the main loop converts that request into the coordinated
shutdown sequence. New TX work is rejected, a waiting TX worker is awakened,
a started burst is closed with a bounded zero-length EOB, RX stops continuous
streaming, and both workers are joined before metadata, streamers, and finally
the shared USRP handle are released. Initialization and worker failures use the
same cleanup path.

Exit output includes the shutdown reason, RX and TX thread status, an RX
summary, and (only when a burst worker actually ran) TX send and asynchronous
summaries. Configuration-only `--tx-enable` still creates no TX thread and
prints no misleading send-success summary.

The no-hardware lifecycle tests exercise waiting-worker shutdown, simulated TX
timeouts and async API errors, RX/TX/initialization failures, repeated stop,
single join/cleanup claims, and process-level SIGINT/SIGTERM handling:

    make test
    cmake -S . -B build -DBUILD_TESTING=ON
    cmake --build build
    ctest --test-dir build --output-on-failure


Using files as source of data
---

To decode data from file, use:

    ./dump1090 --ifile /path/to/binfile

The binary file should be created using `rtl_sdr` like this (or with any other
program that is able to output 8-bit unsigned IQ samples at 2Mhz sample rate).

    rtl_sdr -f 1090000000 -s 2000000 -g 50 output.bin

In the example `rtl_sdr` a gain of 50 is used, simply you should use the highest
gain available for your tuner. This is not needed when calling Dump1090 itself
as it is able to select the highest gain supported automatically.

It is possible to feed the program with data via standard input using
the --ifile option with "-" as argument.

Additional options
---

Dump1090 can be called with other command line options to set a different
gain, frequency, and so forth. For a list of options use:

    ./dump1090 --help

Everything is not documented here should be obvious, and for most users calling
it without arguments at all is the best thing to do.

Reliability
---

By default Dump1090 tries to fix bit errors using the CRC checksum.
The program uses a precomputed syndrome table to quickly identify and correct
up to two bit errors in received messages.

This is indeed able to fix errors and works reliably in my experience,
however if you are interested in very reliable data I suggest to use
the --no-fix command line switch in order to disable error fixing.

Performances and sensibility of detection
---

In my limited experience Dump1090 was able to decode a big number of messages
even in conditions where I encountered problems using other programs, however
no formal test was performed so I can't really claim that this program is
better or worse compared to other similar programs.

If you can capture traffic that Dump1090 is not able to decode properly, drop
me an email with a download link. I may try to improve the detection during
my free time (this is just an hobby project).

Surface position decoding
---

Dump1090 can decode surface position messages (Type Code 5-8), which are
transmitted by aircraft while on the ground (taxiing, waiting at gates, etc.).
These messages include the aircraft's position, ground speed, and ground track.

Surface positions use a different encoding than airborne positions: the CPR
(Compact Position Reporting) format covers only 90 degrees instead of 360,
and requires a reference position within 45 nautical miles for unambiguous
decoding.

Instead of requiring you to configure your receiver's location, Dump1090
automatically computes a reference position by averaging all successfully
decoded airborne positions. This works because if you can receive surface
traffic from an airport, you almost certainly receive airborne traffic too.
The averaged position of overflying aircraft provides a reference that is
close enough (well within the 45 NM requirement) to decode surface positions.

Note: Surface positions will only be displayed once at least one airborne
position has been successfully decoded to establish the reference. Aircraft
on the ground will show with altitude 0 in the interactive display.

Network server features
---

By enabling the networking support with --net Dump1090 starts listening
for clients connections on port 30002 and 30001 (you can change both the
ports if you want, see --help output).

Port 30002
---

Connected clients are served with data ASAP as they arrive from the device
(or from file if --ifile is used) in the raw format similar to the following:

    *8D451E8B99019699C00B0A81F36E;

Every entry is separated by a simple newline (LF character, hex 0x0A).

Port 30001
---

Port 30001 is the raw input port, and can be used to feed Dump1090 with
data in the same format as specified above, with hex messages starting with
a `*` and ending with a `;` character.

So for instance if there is another remote Dump1090 instance collecting data
it is possible to sum the output to a local Dump1090 instance doing something
like this:

    nc remote-dump1090.example.net 30002 | nc localhost 30001

It is important to note that what is received via port 30001 is also
broadcasted to clients listening to port 30002.

In general everything received from port 30001 is handled exactly like the
normal traffic from RTL devices or from file when --ifile is used.

It is possible to use Dump1090 just as an hub using --ifile with /dev/zero
as argument as in the following example:

    ./dump1090 --net-only

Or alternatively to see what's happening on the screen:

    ./dump1090 --net-only --interactive

Then you can feed it from different data sources from the internet.

Port 30003
---

Connected clients are served with messages in SBS1 (BaseStation) format,
similar to:

    MSG,4,,,738065,,,,,,,,420,179,,,0,,0,0,0,0
    MSG,3,,,738065,,,,,,,35000,,,34.81609,34.07810,,,0,0,0,0

This can be used to feed data to various sharing sites without the need to use another decoder.

Antenna
---

Mode S messages are transmitted in the 1090 Mhz frequency. If you have a decent
antenna you'll be able to pick up signals from aircrafts pretty far from your
position, especially if you are outdoor and in a position with a good sky view.

You can easily build a very cheap antenna following the instructions at:

    http://antirez.com/news/46

With this trivial antenna I was able to pick up signals of aircrafts 200+ Km
away from me.

If you are interested in a more serious antenna check the following
resources:

* http://gnuradio.org/data/grcon11/06-foster-adsb.pdf
* http://www.lll.lu/~edward/edward/adsb/antenna/ADSBantenna.html
* http://modesbeast.com/pix/adsb-ant-drawing.gif

Aggressive mode
---

With --aggressive it is possible to activate the *aggressive mode* that is a
modified version of the Mode S packet detection and decoding.
The aggressive mode uses more CPU usually (especially if there are many planes
sending DF17 packets), but can detect a few more messages.

The algorithm in aggressive mode is modified in the following ways:

* Up to two demodulation errors are tolerated (adjacent entries in the magnitude
  vector with the same height). Normally only messages without errors are
  checked.
* It tries to fix DF17 messages trying every two bits combination.

The use of aggressive mode is only advised in places where there is low traffic
in order to have a chance to capture some more messages.

Debug mode
---

The Debug mode is a visual help to improve the detection algorithm or to
understand why the program is not working for a given input.

In this mode messages are displayed in an ASCII-art style graphical
representation, where the individual magnitude bars sampled at 2Mhz are
displayed.

An index shows the sample number, where 0 is the sample where the first
Mode S peak was found. Some additional background noise is also added
before the first peak to provide some context.

To enable debug mode and check what combinations of packets you can
log, use `dump1090 --help` to obtain a list of available debug flags.

Debug mode includes an optional javascript output that is used to visualize
packets using a web browser, you can use the file debug.html under the
'tools' directory to load the generated frames.js file.

How this program works?
---

The code is very documented and written in order to be easy to understand.
For the diligent programmer with a Mode S specification on his hands it
should be trivial to understand how it works.

The algorithms I used were obtained basically looking at many messages
as displayed using a throw-away SDL program, and trying to model the algorithm
based on how the messages look graphically.

How to test the program?
---

If you have an RTLSDR device and you happen to be in an area where there
are aircrafts flying over your head, just run the program and check for signals.

However if you don't have an RTLSDR device, or if in your area the presence
of aircrafts is very limited, you may want to try the sample file distributed
with the Dump1090 distribution under the "testfiles" directory.

Just run it like this:

    ./dump1090 --ifile testfiles/modes1.bin

What is --snip mode?
---

It is just a simple filter that will get raw IQ 8 bit samples in input
and will output a file missing all the parts of the file where I and Q
are lower than the specified <level> for more than 32 samples.

Use it like this:

    cat big.bin | ./dump1090 --snip 25 > small.bin

I used it in order to create a small test file to include inside this
program source code distribution.

Contributing
---

Dump1090 was written during some free time during xmas 2012, it is an hobby
project so I'll be able to address issues and improve it only during
free time, however you are encouraged to send pull requests in order to
improve the program. A good starting point can be the TODO list included in
the source distribution.

Credits
---

Dump1090 was written by Salvatore Sanfilippo <antirez@gmail.com> and the
other contributors that sent patches over the time (check the commits history
for more information) and it is released under the BSD three clause license.
