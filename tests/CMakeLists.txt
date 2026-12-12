cmake_minimum_required(VERSION 3.22)
project(RS485_protocol_tests LANGUAGES C)

enable_testing()
add_executable(master_protocol_test
    master_protocol_test.c
    ../master_f407/App/master_app.c
    ../shared/legacy_protocol.c
    ../shared/rs485_protocol.c)
target_include_directories(master_protocol_test PRIVATE ../shared ../master_f407/App)
set_property(TARGET master_protocol_test PROPERTY C_STANDARD 11)
add_test(NAME master_protocol_test COMMAND master_protocol_test)
