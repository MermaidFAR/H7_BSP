set(flash_dir "${BSP_ROOT}/User_File/Device/Onboard/W25Q64JV")
set(ospi_dir "${BSP_ROOT}/User_File/BSP/OSPI")

add_executable(ospi_w25q64jv_state_machine
    storage_test.cpp
    ${ospi_dir}/bsp_ospi.cpp
    ${flash_dir}/bsp_w25q64jv.cpp)
target_compile_features(ospi_w25q64jv_state_machine PRIVATE cxx_std_17)
target_compile_definitions(ospi_w25q64jv_state_machine PRIVATE USE_HAL_DRIVER STM32H723xx)
target_include_directories(ospi_w25q64jv_state_machine PRIVATE
    stubs ${BSP_ROOT}/Tests/SPIRecovery/stubs
    ${ospi_dir} ${flash_dir} ${BSP_ROOT}/Core/Inc
    ${BSP_ROOT}/Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2)
target_include_directories(ospi_w25q64jv_state_machine SYSTEM PRIVATE
    ${BSP_ROOT}/Drivers/STM32H7xx_HAL_Driver/Inc
    ${BSP_ROOT}/Drivers/CMSIS/Device/ST/STM32H7xx/Include
    ${BSP_ROOT}/Drivers/CMSIS/Include)
target_compile_options(ospi_w25q64jv_state_machine PRIVATE -fpermissive -Wno-int-to-pointer-cast)
add_test(NAME ospi_w25q64jv_state_machine COMMAND ospi_w25q64jv_state_machine)
add_test(NAME ospi_w25q64jv_strict_recovery COMMAND ospi_w25q64jv_state_machine --strict-recovery)
add_test(NAME ospi_w25q64jv_strict_ownership COMMAND ospi_w25q64jv_state_machine --strict-ownership)
