set(USB_STACK "${BSP_ROOT}/Middlewares/ST/STM32_USB_Device_Library")
add_executable(usb_backpressure
    usb_backpressure.cpp
    ${BSP_ROOT}/User_File/BSP/USB/bsp_usb.cpp
    ${BSP_ROOT}/USB_DEVICE/App/usbd_cdc_if.c
    ${USB_STACK}/Class/CDC/Src/usbd_cdc.c)
target_include_directories(usb_backpressure PRIVATE
    stubs
    ${BSP_ROOT}/Tests/SPIRecovery/stubs
    ${BSP_ROOT}/User_File/BSP/USB
    ${BSP_ROOT}/USB_DEVICE/App
    ${USB_STACK}/Core/Inc
    ${USB_STACK}/Class/CDC/Inc)
target_compile_options(usb_backpressure PRIVATE -ffunction-sections -fdata-sections)
target_link_options(usb_backpressure PRIVATE -Wl,--gc-sections)
add_test(NAME usb_backpressure COMMAND usb_backpressure)
