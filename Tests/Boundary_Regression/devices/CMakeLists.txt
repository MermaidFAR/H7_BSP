set(MOTOR "${BSP_ROOT}/User_File/Device/Peripheral/Motor")
set(PROJECT_STUBS "${BSP_ROOT}/Tests/Boundary/stubs")

add_executable(motor_protocol_boundary
    motor_protocol_boundary.cpp
    ${BSP_ROOT}/User_File/System/Health/sys_health.cpp
    ${BSP_ROOT}/User_File/System/Profile/sys_profile.cpp
    ${BSP_ROOT}/User_File/System/Fault/sys_fault.cpp
    ${MOTOR}/DJImotor/dji_motor.cpp
    ${MOTOR}/QDrive/qd4310.c
    ${MOTOR}/DMmotor/dm_motor.cpp
    ${ALGORITHM}/PID/alg_pid.cpp
    ${ALGORITHM}/Filter/IIR/alg_filter_iir.cpp
    ${ALGORITHM}/Basic/alg_basic.cpp)
target_include_directories(motor_protocol_boundary PRIVATE
    stubs ${PROJECT_STUBS}
    ${BSP_ROOT}/User_File/BSP/CAN
    ${BSP_ROOT}/User_File/System/Health ${BSP_ROOT}/User_File/System/Init
    ${BSP_ROOT}/User_File/System/Profile ${BSP_ROOT}/User_File/System/Fault
    ${MOTOR}/DJImotor ${MOTOR}/QDrive ${MOTOR}/DMmotor
    ${ALGORITHM}/PID ${ALGORITHM}/Filter/IIR ${ALGORITHM}/Basic)
add_test(NAME motor_protocol_boundary COMMAND motor_protocol_boundary)
add_test(NAME motor_dm_initial_mode_strict COMMAND motor_protocol_boundary --strict-402)
add_test(NAME motor_dji_outer_loop_strict COMMAND motor_protocol_boundary --strict-403)

add_executable(dob_adrc_eso_boundary
    dob_adrc_eso_boundary.cpp
    ${ALGORITHM}/DOB/alg_dob.cpp
    ${ALGORITHM}/ADRC/alg_adrc.cpp
    ${ALGORITHM}/ESO/alg_eso.cpp
    ${ALGORITHM}/Basic/alg_basic.cpp)
target_include_directories(dob_adrc_eso_boundary PRIVATE
    ${PROJECT_STUBS}
    ${ALGORITHM}/Basic ${ALGORITHM}/DOB ${ALGORITHM}/ADRC ${ALGORITHM}/ESO)
add_test(NAME dob_adrc_eso_boundary COMMAND dob_adrc_eso_boundary)

# Exercise the production PRIMASK wrappers with immediate preemption on release.
add_executable(atomic_snapshot atomic_snapshot.cpp atomic_snapshot_c.c)
target_include_directories(atomic_snapshot PRIVATE
    ${BSP_ROOT}/User_File/System/Critical ${BSP_ROOT}/Tests/System_HIL_Bench/stubs)
target_include_directories(atomic_snapshot SYSTEM PRIVATE ${BSP_ROOT}/Drivers/CMSIS/Core/Include)
target_compile_definitions(atomic_snapshot PRIVATE __PROGRAM_START=main)
target_compile_options(atomic_snapshot PRIVATE -UNDEBUG)
add_test(NAME atomic_snapshot_restore_and_preemption COMMAND atomic_snapshot)
