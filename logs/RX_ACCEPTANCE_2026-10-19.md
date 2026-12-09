# UHD RX acceptance — 2026-10-19

## Result

PASS for the documented 30-minute RX acceptance profile. TX was not created or
enabled.

## Hardware and software

- Device: LibreSDR_B220mini / B210, serial WUVVMLB
- Connection: USB 3, 5000 Mbit/s
- UHD used by dump1090: 4.10.0.0
- RX: channel 0, RX2, 1090 MHz, 2 MS/s, 2 MHz analog bandwidth
- Accepted gain: 60 dB

## Native-CRC test

Command profile: 120-second timeout, `--raw --no-fix`, 60 dB. UHD setup time
left 117.9 seconds of streaming.

- Samples: 235,834,200
- Average rate: 2.000 MS/s
- Overflows/timeouts/dropped blocks: 0/0/0
- Valid preambles: 1,567
- Native good-CRC messages: 495
- Frame format: 230 short, 265 long, 0 invalid
- DF17/18 frames independently CRC-checked: 187; failures: 0

Evidence: `rx-native-crc-g60.raw`, `rx-native-crc-g60.log`.

## 30-minute production-path test

Command profile: 1800-second timeout, normal correction, `--raw --net`, 60 dB.
UHD setup time left 1797.9 seconds of streaming.

- Samples: 3,595,485,720
- Average rate: 2.000 MS/s
- Overflows/timeouts/dropped blocks: 0/0/0
- Valid preambles: 13,843
- Demodulated: 1,640
- Native good-CRC messages: 1,533
- Corrected messages: 62
- Total usable/output messages: 1,595
- Frame format: 796 short, 799 long, 0 invalid
- DF counts: 0=484, 5=1, 11=311, 16=43, 17=583, 20=81, 21=92
- Direct ICAO addresses: 5
- Network listeners verified: 30001, 30002, 30003, 8080
- HTTP `data.json` returned valid JSON
- Observed process load: about 5.9% CPU and 19,004 KiB RSS
- No matching kernel USB reset/disconnect/error during the test window
- Device was rediscovered successfully after shutdown

Evidence: `rx-soak-30m.raw`, `rx-soak-30m.log`.

## Gain diagnosis

At 40 dB, 108.0 seconds of streaming had perfect transport statistics but no
good-CRC messages. A two-second SC16 capture had an RMS component amplitude of
11.28 and mapped almost entirely to values 126/127 with the current U8
conversion. At 60 dB the capture had RMS 91.75, clear signal excursions, and
the native-CRC test passed. No decoder threshold or IQ conversion change was
needed.

## Regression

`./dump1090 --ifile testfiles/modes1.bin --stats` completed successfully with
217 total usable messages.

## SHA-256 evidence hashes

    4f96a995f33889aa0c4aa6382b1353a9588843ea416e7921748fe7a41e557d11  rx-native-crc-g60.raw
    864010dc922c42ce2f8487962f7fdf0b4b86a5598b127e8a10254ef698d70b44  rx-native-crc-g60.log
    ecaf4c965348fef057567e7b70c553c17221b6f2398df02127b681acb27d0ff8  rx-soak-30m.raw
    5c8c0ab8141836e2a5b482e35928e45eb5b32f8469ebc008fb7a2f028ddc16b9  rx-soak-30m.log
