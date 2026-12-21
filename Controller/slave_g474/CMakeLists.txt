# Sources derived from the corresponding CubeMX CMake project.
set(cube_sources
    Core/Src/main.c
    Core/Src/gpio.c
    Core/Src/adc.c
    Core/Src/dma.c
    Core/Src/spi.c
    Core/Src/tim.c
    Core/Src/usart.c
    Core/Src/stm32g4xx_it.c
    Core/Src/stm32g4xx_hal_msp.c
    Core/Src/sysmem.c
    Core/Src/syscalls.c
    startup_stm32g474xx.s
    Core/Src/system_stm32g4xx.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_adc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_ll_adc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_rcc_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_flash_ramfunc.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_gpio.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_exti.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_dma.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_dma_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_pwr_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_cortex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_spi_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_tim_ex.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_uart.c
    Drivers/STM32G4xx_HAL_Driver/Src/stm32g4xx_hal_uart_ex.c
)

set(axis_sources
    Lib/Src/FOC_Math.c Lib/Src/FOC_Control.c Lib/Src/PID_Control.c
    Lib/Src/ssi.c Lib/Src/pos_process.c Lib/Src/tracking.c
    Lib/Src/flash_params.c Lib/Src/slave_app.c Lib/Src/slave_legacy.c
    Experiments/Src/Experiment_Control.c Experiments/Src/Experiment_Baseline.c
    Experiments/Src/Experiment_ESO.c Experiments/Src/Experiment_FixedFeedforward.c
    Experiments/Src/Experiment_FixedFF_Sweep.c Experiments/Src/Experiment_LearningFeedforward.c)

foreach(axis IN ITEMS SP FY)
    add_firmware(DMG474_${axis} STM32G474xx G4 STM32G474xx_FLASH.ld
        ${cube_sources} ${axis_sources})
    target_include_directories(DMG474_${axis} PRIVATE Lib/Inc Experiments/Inc)
endforeach()
target_compile_definitions(DMG474_SP PRIVATE SLAVE_AXIS=0)
target_compile_definitions(DMG474_FY PRIVATE SLAVE_AXIS=1)
