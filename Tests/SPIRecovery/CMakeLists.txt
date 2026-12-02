cmake_minimum_required(VERSION 3.22)
project(spi_recovery_regression LANGUAGES CXX)
get_filename_component(root "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(algorithm ${root}/User_File/Middleware/Algorithm)
set(imu ${root}/User_File/Device/Onboard/BMI088)
add_executable(spi_recovery_test spi_recovery_test.cpp
    ${root}/User_File/BSP/SPI/bsp_spi.cpp ${imu}/bsp_bmi088.cpp)
target_compile_features(spi_recovery_test PRIVATE cxx_std_17)
target_compile_definitions(spi_recovery_test PRIVATE USE_HAL_DRIVER STM32H723xx)
target_include_directories(spi_recovery_test PRIVATE stubs ${root}/User_File/BSP/SPI
    ${root}/Core/Inc ${imu} ${algorithm}/Basic ${algorithm}/Matrix
    ${algorithm}/PID ${algorithm}/Filter/IIR ${algorithm}/Filter/VQF ${algorithm}/Quaternion
    ${root}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)
target_include_directories(spi_recovery_test SYSTEM PRIVATE ${root}/Drivers/STM32H7xx_HAL_Driver/Inc
    ${root}/Drivers/CMSIS/Device/ST/STM32H7xx/Include ${root}/Drivers/CMSIS/Include
    ${root}/Middlewares/ST/ARM/DSP/Inc)
# The bundled CMSIS headers cast MCU pointers to 32-bit register addresses.
target_compile_options(spi_recovery_test PRIVATE -fpermissive -Wno-int-to-pointer-cast
    -ffunction-sections -fdata-sections)
target_link_options(spi_recovery_test PRIVATE -Wl,--gc-sections)
enable_testing()
foreach(scenario idle normal dma_timeout spi_abort_error late_completion imu_retry dma_reinit_error)
    add_test(NAME spi_${scenario} COMMAND spi_recovery_test ${scenario})
endforeach()
