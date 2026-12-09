# USRP TX/RX hardware loopback acceptance

Date: 2026-10-30  
Result: **PASS**

## Device and topology

- UHD 4.10.0.0
- LibreSDR_B220mini, reported by UHD as B210
- Serial: WUVVMLB
- USB: USB 3
- Working RF path: channel 1 `TX/RX` to channel 1 `RX2`
- Test premise: channel 1 `TX/RX` is connected to channel 1 `RX2` through
  an external attenuator with no antenna attached. Software cannot verify the
  physical attenuator or antenna state.

Both FPGA register loopback tests passed during every initialization.

## Streaming acceptance

The UHD full-duplex benchmark ran for 10 seconds at 2 MS/s:

- RX samples: 20,049,607
- TX samples: 20,075,640
- RX dropped samples, overruns, sequence errors, and timeouts: 0
- TX underruns, sequence errors, and timeouts: 0

The application zero-IQ finite burst also passed:

- Requested/sent: 200,000/200,000 samples
- Burst ACKs: 1
- Underflows, sequence errors, time errors, timeouts, and API errors: 0

## RF waveform acceptance

The original 2 MS/s vector contains one sample per 0.5 us PPM chip. Direct RF
transmission at that rate produced distorted frames after the analog path. The
accepted waveform duplicates each complex sample and transmits at 4 MS/s, so
the RF timing is unchanged while each PPM chip has two samples. It is repeated
100 times to avoid startup transients.

Prepare the finite test vector:

    tools/prepare_loopback_iq.pl \
        ../ADSB-Out-master/Samples.iq8s \
        /tmp/dump1090-loopback-4msps.iq8s 2 100

Accepted parameters:

- RX: channel 1, RX2, 2 MS/s, 1090 MHz, 2 MHz bandwidth, 50 dB gain
- TX: channel 1, TX/RX, 4 MS/s, 1090 MHz, 5 MHz bandwidth, 30 dB gain
- TX burst: 409,600 complex samples, 102.4 ms
- Decoder: CRC checking enabled, bit correction disabled

Observed RF result:

- Expected message 1 recovered: `8DABCDEF5837703A064BB82E019E`
- Expected message 2 recovered: `8DABCDEF58377416EFFAF73EF33E`
- Valid preambles: 189
- Demodulated frames: 180
- Good CRC frames: 180
- Corrected frames: 0
- RX rate: 2.000 MS/s
- RX overflows, timeouts, and dropped blocks: 0
- Peak sc16 component: 4006/32768
- Clipped components: 0
- TX requested/sent: 409,600/409,600 samples
- Burst ACKs: 1
- TX underflows, sequence errors, time errors, unknown events, and API errors: 0

The command was stopped by a five-second `timeout` wrapper after the finite TX
burst completed, so process exit status 124 is expected and is not a test
failure.
