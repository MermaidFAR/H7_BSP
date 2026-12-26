cmake_minimum_required(VERSION 3.22)
project(H7_System_HIL LANGUAGES C CXX)
set(CMAKE_C_STANDARD 11)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
set(USER "${ROOT}/User_File")
set(ALG "${USER}/Middleware/Algorithm")
set(MOTOR "${USER}/Device/Peripheral/Motor")
set(DSP "${ROOT}/Drivers/CMSIS/DSP")
find_package(Boost CONFIG REQUIRED COMPONENTS json)

add_executable(system_hil
    test_system_hil_scenarios.cpp virtual_robot_rig.cpp stubs/virtual_hal.cpp
    ${DSP}/Source/FastMathFunctions/arm_sin_f32.c
    ${DSP}/Source/FastMathFunctions/arm_cos_f32.c
    ${DSP}/Source/CommonTables/arm_common_tables.c)
set(PRODUCTION
    ${USER}/System/Profile/sys_profile.cpp ${USER}/System/Fault/sys_fault.cpp
    ${USER}/System/Health/sys_health.cpp ${USER}/BSP/CAN/bsp_can.c
    ${MOTOR}/DJImotor/dji_motor.cpp ${MOTOR}/DMmotor/dm_motor.cpp ${MOTOR}/QDrive/qd4310.c
    ${USER}/Application/PowerControl/power_control.cpp ${USER}/Application/SpinMode/spin_mode.cpp
    ${ALG}/RLS/alg_rls.cpp ${ALG}/PID/alg_pid.cpp ${ALG}/FSM/alg_fsm.cpp
    ${ALG}/Basic/alg_basic.cpp ${ALG}/Filter/IIR/alg_filter_iir.cpp ${ALG}/Matrix/alg_matrix.cpp)
target_sources(system_hil PRIVATE ${PRODUCTION})
target_include_directories(system_hil PRIVATE stubs ${USER}/System/Critical ${USER}/System/Init)
foreach(source IN LISTS PRODUCTION)
    get_filename_component(directory "${source}" DIRECTORY)
    target_include_directories(system_hil PRIVATE "${directory}")
endforeach()
target_include_directories(system_hil SYSTEM PRIVATE ${DSP}/Include ${ROOT}/Drivers/CMSIS/Core/Include)
# 主机有自己的进程入口。保留 CMSIS 的浮点正弦表与插值实现。
target_compile_definitions(system_hil PRIVATE __PROGRAM_START=main ARM_DSP_CONFIG_TABLES ARM_FAST_ALLOW_TABLES ARM_TABLE_SIN_F32)
target_compile_options(system_hil PRIVATE -Wall -Wextra -Werror=return-type)
option(HIL_SANITIZE "Enable ASan and UBSan" ON)
if(HIL_SANITIZE)
    target_compile_options(system_hil PRIVATE -fsanitize=address,undefined -fno-sanitize-recover=all -fno-omit-frame-pointer)
    target_link_options(system_hil PRIVATE -fsanitize=address,undefined -no-pie)
endif()
target_link_libraries(system_hil PRIVATE Boost::json m)

enable_testing()
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/reports")
foreach(scenario IN ITEMS normal_boot_and_spin_cruise single_motor_disconnect_and_recovery
        power_brownout_and_compound_fault can_bus_backpressure_isolation
        power_control_rls_and_budget_cap health_seqlock_and_stale_guard profile_and_crash_relay)
    add_test(NAME ${scenario} COMMAND system_hil "${scenario}" "${CMAKE_CURRENT_BINARY_DIR}/reports/${scenario}.json")
endforeach()
