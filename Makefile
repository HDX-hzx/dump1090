CFLAGS?=-O2 -g -Wall -W $(shell pkg-config --cflags librtlsdr uhd)
LDLIBS+=$(shell pkg-config --libs librtlsdr uhd) -lpthread -lm
CC?=gcc
PROGNAME=dump1090


all: dump1090 adsb_mock

%.o: %.c
	$(CC) $(CFLAGS) -c $<

dump1090.o interactive_tx.o tx_worker.o: terminal_style.h
dump1090.o rx_group.o: rx_group.h
dump1090.o rx_iq.o test_position_decode.o: rx_iq.h

dump1090: dump1090.o tx_async.o tx_worker.o lifecycle.o tx_iq.o tx_queue.o adsb_tx.o interactive_tx.o rx_group.o rx_iq.o anet.o
	$(CC) -g -o dump1090 dump1090.o tx_async.o tx_worker.o lifecycle.o tx_iq.o tx_queue.o adsb_tx.o interactive_tx.o rx_group.o rx_iq.o anet.o $(LDFLAGS) $(LDLIBS)

adsb_mock.o: interactive_tx.h rx_group.h terminal_style.h

adsb_mock: adsb_mock.o interactive_tx.o adsb_tx.o tx_iq.o rx_group.o dump1090
	$(CC) -g -o adsb_mock adsb_mock.o interactive_tx.o adsb_tx.o tx_iq.o rx_group.o $(LDFLAGS) $(LDLIBS)

test_tx_async: test_tx_async.o tx_async.o
	$(CC) -g -o test_tx_async test_tx_async.o tx_async.o $(LDFLAGS) $(LDLIBS)

test_lifecycle: test_lifecycle.o tx_worker.o lifecycle.o
	$(CC) -g -o test_lifecycle test_lifecycle.o tx_worker.o lifecycle.o $(LDFLAGS) $(LDLIBS)

test_signals: test_signals.o dump1090
	$(CC) -g -o test_signals test_signals.o $(LDFLAGS)

test_tx_iq: test_tx_iq.o tx_iq.o
	$(CC) -g -o test_tx_iq test_tx_iq.o tx_iq.o $(LDFLAGS)

test_tx_iq_loopback: test_tx_iq_loopback.o tx_iq.o dump1090
	$(CC) -g -o test_tx_iq_loopback test_tx_iq_loopback.o tx_iq.o $(LDFLAGS)

test_tx_worker_iq: test_tx_worker_iq.o tx_worker.o tx_iq.o
	$(CC) -g -o test_tx_worker_iq test_tx_worker_iq.o tx_worker.o tx_iq.o $(LDFLAGS) $(LDLIBS)

test_adsb_tx: test_adsb_tx.o adsb_tx.o tx_iq.o
	$(CC) -g -o test_adsb_tx test_adsb_tx.o adsb_tx.o tx_iq.o $(LDFLAGS) $(LDLIBS)

test_tx_queue: test_tx_queue.o tx_queue.o tx_iq.o
	$(CC) -g -o test_tx_queue test_tx_queue.o tx_queue.o tx_iq.o $(LDFLAGS) $(LDLIBS)

test_interactive_tx: test_interactive_tx.o interactive_tx.o adsb_tx.o tx_iq.o
	$(CC) -g -o test_interactive_tx test_interactive_tx.o interactive_tx.o adsb_tx.o tx_iq.o $(LDFLAGS) $(LDLIBS)

test_position_decode: test_position_decode.o adsb_tx.o tx_iq.o rx_iq.o dump1090
	$(CC) -g -o test_position_decode test_position_decode.o adsb_tx.o tx_iq.o rx_iq.o $(LDFLAGS) $(LDLIBS)

test_rx_group: test_rx_group.o rx_group.o adsb_tx.o tx_iq.o
	$(CC) -g -o test_rx_group test_rx_group.o rx_group.o adsb_tx.o tx_iq.o $(LDFLAGS) $(LDLIBS)

test_mock_console: test_mock_console.o adsb_mock
	$(CC) -g -o test_mock_console test_mock_console.o $(LDFLAGS)

test: test_tx_async test_lifecycle test_signals test_tx_iq test_tx_worker_iq test_tx_iq_loopback test_adsb_tx test_tx_queue test_interactive_tx test_position_decode test_rx_group test_mock_console
	./test_tx_async
	./test_lifecycle
	./test_signals
	./test_tx_iq
	./test_tx_worker_iq
	./test_adsb_tx
	./test_tx_queue
	./test_interactive_tx
	./test_position_decode
	./test_rx_group
	./test_mock_console
	@./test_tx_iq_loopback ../ADSB-Out-master/Samples.iq8s ./dump1090; status=$$?; test $$status -eq 0 -o $$status -eq 77

clean:
	rm -f *.o dump1090 adsb_mock test_tx_async test_lifecycle test_signals test_tx_iq test_tx_iq_loopback test_tx_worker_iq test_adsb_tx test_tx_queue test_interactive_tx test_position_decode test_rx_group test_mock_console
