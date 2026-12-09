# Interactive USRP TX/RX hardware loopback acceptance

Date: 2026-11-19 (Asia/Shanghai)

## Hardware and RF path

- UHD 4.10.0.0
- LibreSDR_B220mini, reported as B210
- Serial: WUVVMLB
- USB 3
- Conducted loopback: physical channel 1 `TX/RX` to channel 1 `RX2`
- RX: 1090 MHz, 2 MS/s, 2 MHz bandwidth, 50 dB gain
- TX: 1090 MHz, 4 MS/s, 5 MHz bandwidth, 30 dB gain
- Interactive waveform: 2x interpolation, 100 repeats

Both UHD FPGA register loopback tests passed. The device opened with
`--uhd-args type=b200`; the serial-only selector was not accepted by this
compatible device/UHD combination even though discovery reported the serial.

## Command

    ./dump1090 --source uhd --uhd-args type=b200 \
        --channel 1 --antenna RX2 --bandwidth 2000000 --gain 50 \
        --uhd-stats-interval 2 \
        --tx-console --tx-channel 1 --tx-antenna TX/RX \
        --tx-rate 4000000 --tx-bandwidth 5000000 --tx-gain 30 \
        --tx-repeat 100 --tx-iq-dir tx_iq --raw

## Task 1: airborne position

Input:

- ICAO: ABCDEF
- latitude: 12.34
- longitude: 56.78
- barometric altitude: 10000 ft

Generated and received with valid CRC:

    *8DABCDEF5837803A064BB8C7D437;
    *8DABCDEF58378416EFFAF7D72697;

IQ output: `tx_iq/000001_ABCDEF_position.iq8s`

TX result: 409600 requested and sent samples, zero partial sends/timeouts,
zero async errors, one burst ACK.

## Task 2: identification

Input:

- ICAO: 4B9696
- callsign: TEST123
- emitter category: 1

Generated and received with valid CRC:

    *8D4B9696215054D4C72CE003696F;

IQ output: `tx_iq/000002_4B9696_identification.iq8s`

TX result: 201600 requested and sent samples, zero partial sends/timeouts,
zero async errors, one burst ACK.

## Final coordinated shutdown

Ctrl+C result:

- shutdown reason: SIGINT
- RX thread: stopped
- TX thread: stopped
- pending TX tasks: 0
- completed TX tasks: 2
- RX samples: 136449480 at 2.000 MS/s
- RX overflows/timeouts/dropped blocks: 0/0/0
- usable decoded messages: 257
- aggregate TX requested/sent samples: 611200/611200
- TX partial sends/timeouts: 0/0
- TX underflow/sequence/time/unknown/API errors: 0/0/0/0/0
- burst ACKs: 2

Result: PASS.

## Software verification

- `make test`: PASS
- CMake build: PASS
- CTest: 10/10 PASS
- Software IQ loopback: 2 messages, 2 good CRC, 0 corrections

