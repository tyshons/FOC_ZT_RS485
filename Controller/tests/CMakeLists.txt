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

add_executable(sensor_test sensor_test.c ../slave_g474/Lib/Src/FOC_Math.c)
target_include_directories(sensor_test PRIVATE ../slave_g474/Lib/Inc
    ../slave_g474/Core/Inc ../slave_g474/Experiments/Inc)
if(NOT MSVC)
    target_link_libraries(sensor_test PRIVATE m)
endif()
add_test(NAME sensor_test COMMAND sensor_test)

add_executable(slave_dma_test slave_dma_test.c ../shared/legacy_protocol.c ../shared/rs485_protocol.c)
target_include_directories(slave_dma_test PRIVATE ../shared ../slave_g474/Lib/Inc ../slave_g474/Core/Inc)
add_test(NAME slave_dma_test COMMAND slave_dma_test)

add_executable(control_test control_test.c ../slave_g474/Lib/Src/FOC_Math.c
    ../slave_g474/Lib/Src/PID_Control.c ../slave_g474/Lib/Src/pos_process.c)
target_include_directories(control_test PRIVATE ../slave_g474/Lib/Inc
    ../slave_g474/Core/Inc ../slave_g474/Experiments/Inc)
if(NOT MSVC)
    target_link_libraries(control_test PRIVATE m)
endif()
add_test(NAME control_test COMMAND control_test)
