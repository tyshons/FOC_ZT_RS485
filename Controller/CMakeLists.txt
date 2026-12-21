cmake_minimum_required(VERSION 3.22)
project(FOC_ZT_RS485 LANGUAGES C ASM)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

add_library(wire_protocol STATIC shared/legacy_protocol.c shared/rs485_protocol.c)
target_include_directories(wire_protocol PUBLIC shared)

function(add_firmware name device family linker)
    add_executable(${name} ${ARGN})
    set_target_properties(${name} PROPERTIES SUFFIX ".elf"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/firmware")
    target_compile_definitions(${name} PRIVATE USE_HAL_DRIVER ${device})
    target_include_directories(${name} PRIVATE
        Core/Inc
        Drivers/STM32${family}xx_HAL_Driver/Inc
        Drivers/STM32${family}xx_HAL_Driver/Inc/Legacy
        Drivers/CMSIS/Device/ST/STM32${family}xx/Include
        Drivers/CMSIS/Include)
    set(script "${CMAKE_CURRENT_SOURCE_DIR}/${linker}")
    set_property(TARGET ${name} APPEND PROPERTY LINK_DEPENDS "${script}")
    target_link_options(${name} PRIVATE
        "-T${script}" --specs=nano.specs --specs=nosys.specs
        "-Wl,-Map=${CMAKE_BINARY_DIR}/firmware/${name}.map"
        -Wl,--gc-sections -Wl,--print-memory-usage)
    target_link_libraries(${name} PRIVATE wire_protocol m)
    add_custom_command(TARGET ${name} POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex "$<TARGET_FILE:${name}>" "$<TARGET_FILE_DIR:${name}>/${name}.hex"
        COMMAND ${CMAKE_OBJCOPY} -O binary "$<TARGET_FILE:${name}>" "$<TARGET_FILE_DIR:${name}>/${name}.bin"
        COMMAND ${CMAKE_SIZE} "$<TARGET_FILE:${name}>"
        VERBATIM)
endfunction()

add_subdirectory(master_f407)
add_subdirectory(slave_g474)
