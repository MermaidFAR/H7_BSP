cmake_minimum_required(VERSION 3.22)
project(H7_BSP_Boundary_Regression LANGUAGES C CXX)

get_filename_component(DEFAULT_BSP_ROOT "${CMAKE_CURRENT_LIST_DIR}/../.." ABSOLUTE)
set(BSP_ROOT "${DEFAULT_BSP_ROOT}" CACHE PATH "Firmware source tree for host boundary regression")
set(ALGORITHM "${BSP_ROOT}/User_File/Middleware/Algorithm")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Werror=return-type
    $<$<COMPILE_LANGUAGE:CXX>:-fno-exceptions>
    $<$<COMPILE_LANGUAGE:CXX>:-fno-rtti>)

enable_testing()
add_subdirectory(estimators)
add_subdirectory(storage)
add_subdirectory(devices)
add_subdirectory(usb)

# Compile the production TIM5 reader with a simulated update flag and a real C caller.
add_executable(timestamp_boundary timestamp/timestamp_test.cpp timestamp/c_reader.c
    ${BSP_ROOT}/User_File/System/Timestamp/sys_timestamp.cpp)
target_include_directories(timestamp_boundary PRIVATE
    ${BSP_ROOT}/User_File/System/Timestamp timestamp devices/stubs)
target_compile_options(timestamp_boundary PRIVATE -UNDEBUG)
add_test(NAME timestamp_rollover_and_c_api COMMAND timestamp_boundary)
