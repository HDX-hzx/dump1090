# CMake generated Testfile for 
# Source directory: /home/hdx/e304/dump1090-master
# Build directory: /home/hdx/e304/dump1090-master/build-tx-iq
# 
# This file includes the relevant testing commands required for 
# testing this directory and lists subdirectories to be tested as well.
add_test(tx_async_classification "/home/hdx/e304/dump1090-master/build-tx-iq/test_tx_async")
set_tests_properties(tx_async_classification PROPERTIES  _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;61;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(lifecycle_simulation "/home/hdx/e304/dump1090-master/build-tx-iq/test_lifecycle")
set_tests_properties(lifecycle_simulation PROPERTIES  _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;76;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(tx_iq_file_conversion "/home/hdx/e304/dump1090-master/build-tx-iq/test_tx_iq")
set_tests_properties(tx_iq_file_conversion PROPERTIES  _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;87;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(tx_worker_iq_mock_backend "/home/hdx/e304/dump1090-master/build-tx-iq/test_tx_worker_iq")
set_tests_properties(tx_worker_iq_mock_backend PROPERTIES  _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;102;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(tx_iq_software_loopback "/home/hdx/e304/dump1090-master/build-tx-iq/test_tx_iq_loopback" "/home/hdx/e304/dump1090-master/../ADSB-Out-master/Samples.iq8s" "/home/hdx/e304/dump1090-master/build-tx-iq/dump1090")
set_tests_properties(tx_iq_software_loopback PROPERTIES  SKIP_RETURN_CODE "77" TIMEOUT "10" _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;120;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(signal_shutdown "/home/hdx/e304/dump1090-master/build-tx-iq/test_signals")
set_tests_properties(signal_shutdown PROPERTIES  TIMEOUT "10" _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;137;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
add_test(decode_sample "/home/hdx/e304/dump1090-master/build-tx-iq/dump1090" "--ifile" "/home/hdx/e304/dump1090-master/testfiles/modes1.bin" "--stats")
set_tests_properties(decode_sample PROPERTIES  PASS_REGULAR_EXPRESSION "217 total usable messages" TIMEOUT "10" _BACKTRACE_TRIPLES "/home/hdx/e304/dump1090-master/CMakeLists.txt;140;add_test;/home/hdx/e304/dump1090-master/CMakeLists.txt;0;")
