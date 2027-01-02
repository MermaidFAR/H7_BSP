cmake_minimum_required(VERSION 3.22)
project(H7_CLI LANGUAGES C CXX)
enable_testing()
option(SANITIZE "Enable ASan and UBSan" OFF)
if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all -fno-pie)
    add_link_options(-fsanitize=address,undefined -no-pie)
endif()
include(../../cmake/embedded_cli.cmake)
include(../../cmake/flashdb.cmake)
set(user ../../User_File)
set(sys ${user}/System)
set(alg ${user}/Middleware/Algorithm)
set(eric ${user}/Device/Peripheral/EricTool)
add_executable(cli_test cli_test.cpp channel_writer.c ${user}/Task/Control_Task.cpp ${user}/Task/Transport_Task.cpp
    ${sys}/Control/sys_control.cpp ${sys}/Control/sys_identification.cpp ${sys}/Health/sys_safety.cpp
    ${sys}/CLI/sys_cli.cpp ${sys}/Transport/sys_transport.cpp
    ${alg}/SysID/alg_sysid_excitation.cpp ${alg}/Basic/alg_basic.cpp
    ${sys}/Profile/sys_profile.cpp ${sys}/Fault/sys_fault.cpp ${eric}/erictool.cpp
    ${sys}/Storage/fal_w25q64jv_port.cpp ${sys}/Storage/sys_param.cpp
    ${sys}/Storage/sys_blackbox_capture.cpp ${sys}/Storage/sys_storage_service.cpp
    ${sys}/Storage/sys_event.cpp ${sys}/Storage/sys_event_health.cpp
    ${sys}/Storage/sys_bb02.cpp
    ${sys}/Storage/sys_recording.cpp
    ${sys}/Storage/sys_snapshot.cpp
    ${sys}/Storage/sys_blackbox.cpp ${sys}/Storage/sys_storage.cpp ${sys}/Storage/sys_virtual_fat.cpp)
target_include_directories(cli_test PRIVATE stubs ${sys}/Control ${sys}/Health ${user}/Task ${alg}/Basic ${alg}/SysID ${alg}/Matrix
    ../VirtualFAT/stubs ../Storage/stubs ../Boundary/stubs
    ${sys}/CLI ${sys}/Init ${sys}/Timestamp ${sys}/Transport ${sys}/Profile ${sys}/Fault ${user}/BSP/USB ${eric})
target_compile_definitions(cli_test PRIVATE H7_USB_USE_CHERRYUSB=1 H7_HOST_TEST=1)
target_compile_features(cli_test PRIVATE cxx_std_17)
target_compile_options(cli_test PRIVATE -UNDEBUG -Wall -Wextra -Wdouble-promotion -Wshadow -Werror)
target_link_libraries(cli_test PRIVATE FlashDB EmbeddedCLI)
foreach(scenario demo_check motor_list typed health_profile_imu param sysid_blackbox crash_msc eric_transport input channels control_services task_services events)
    add_test(NAME cli_${scenario} COMMAND cli_test ${scenario})
    set_tests_properties(cli_${scenario} PROPERTIES TIMEOUT 10)
endforeach()
