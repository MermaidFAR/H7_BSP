cmake_minimum_required(VERSION 3.22)
project(VirtualFAT LANGUAGES C CXX)
enable_testing()
option(SANITIZE "ASan and UBSan" OFF)
if(SANITIZE)
    add_compile_options(-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all -fno-pie)
    add_link_options(-fsanitize=address,undefined -no-pie)
endif()
include(../../cmake/flashdb.cmake)
set(sys ../../User_File/System)
set(eric ../../User_File/Device/Peripheral/EricTool)
set(usb ../../User_File/BSP/USB)
set(cherry ../../Third_Party/CherryUSB)
add_executable(export_disk export_disk.cpp composite.cpp
    ${sys}/Health/sys_safety.cpp
    ${sys}/Storage/sys_virtual_fat.cpp ${sys}/Storage/sys_storage.cpp
    ${sys}/Storage/fal_w25q64jv_port.cpp ${sys}/Storage/sys_blackbox_capture.cpp
    ${sys}/Storage/sys_bb02.cpp
    ${sys}/Storage/sys_recording.cpp
    ${sys}/Storage/sys_snapshot.cpp
    ${sys}/Storage/sys_blackbox.cpp
    ${sys}/Storage/sys_event.cpp ${sys}/Storage/sys_event_health.cpp
    ${sys}/Storage/sys_param.cpp ${sys}/Profile/sys_profile.cpp ${sys}/Fault/sys_fault.cpp
    ${eric}/erictool.cpp ${usb}/bsp_usb.cpp ${usb}/bsp_usb_cherry.cpp
    ${cherry}/core/usbd_core.c ${cherry}/class/cdc/usbd_cdc_acm.c
    ../../cmake/cherryusb/msc_adapter.c)
target_include_directories(export_disk PRIVATE stubs ${sys}/Health ../Storage/stubs
    ${sys}/Fault ${sys}/Profile ${usb} ${eric})
target_include_directories(export_disk SYSTEM PRIVATE ${cherry} ${cherry}/core
    ${cherry}/common ${cherry}/class/cdc ${cherry}/class/msc ${cherry}/port/dwc2)
target_compile_definitions(export_disk PRIVATE H7_USB_USE_CHERRYUSB=1 H7_HOST_TEST=1)
target_compile_features(export_disk PRIVATE cxx_std_17)
target_compile_options(export_disk PRIVATE -UNDEBUG
    "$<$<COMPILE_LANGUAGE:CXX>:-Wall;-Wextra;-Wdouble-promotion;-Wshadow;-Werror>")
target_link_libraries(export_disk PRIVATE FlashDB)
add_test(NAME composite_and_export COMMAND export_disk)
set_tests_properties(composite_and_export PROPERTIES TIMEOUT 15)
add_test(NAME independent_fat16_and_csv COMMAND python3 ${CMAKE_CURRENT_SOURCE_DIR}/read_disk.py)
set_tests_properties(independent_fat16_and_csv PROPERTIES DEPENDS composite_and_export)
