cmake_minimum_required(VERSION 3.22)
project(H7Storage LANGUAGES C CXX)
enable_testing()
option(SANITIZE "Run with ASan and UBSan" OFF)
if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all -fno-pie)
    add_link_options(-fsanitize=address,undefined -no-pie)
endif()
include(../../cmake/flashdb.cmake)
set(sys ../../User_File/System)
find_package(Threads REQUIRED)
add_executable(storage_test storage_test.cpp
    ${sys}/Fault/sys_fault.cpp
    ${sys}/Health/sys_health.cpp ${sys}/Health/sys_status.cpp
    ${sys}/Profile/sys_profile.cpp
    ${sys}/Storage/fal_w25q64jv_port.cpp
    ${sys}/Storage/sys_param.cpp
    ${sys}/Storage/sys_blackbox_capture.cpp
    ${sys}/Storage/sys_event.cpp ${sys}/Storage/sys_event_health.cpp
    ${sys}/Storage/sys_bb02.cpp
    ${sys}/Storage/sys_recording.cpp
    ${sys}/Storage/sys_snapshot.cpp
    ${sys}/Storage/sys_blackbox.cpp
    ${sys}/Storage/sys_storage.cpp)
target_include_directories(storage_test PRIVATE stubs ${sys}/Fault ${sys}/Health ${sys}/Profile
    ${sys}/Init ../System_HIL_Bench/stubs)
target_compile_features(storage_test PRIVATE cxx_std_17)
target_compile_options(storage_test PRIVATE -Wall -Wextra -Wshadow -Wdouble-promotion -Werror)
target_compile_definitions(storage_test PRIVATE H7_HOST_TEST=1)
target_link_libraries(storage_test PRIVATE FlashDB Threads::Threads)
foreach(scenario codec snapshots boot_export reuse_old_logs switch params ring rollover crash msc failure concurrent events hold event_save event_reboot)
    add_test(NAME ${scenario} COMMAND storage_test ${scenario})
    set_tests_properties(${scenario} PROPERTIES TIMEOUT 45)
endforeach()
set_tests_properties(event_save PROPERTIES FIXTURES_SETUP incident)
set_tests_properties(event_reboot PROPERTIES FIXTURES_REQUIRED incident)
