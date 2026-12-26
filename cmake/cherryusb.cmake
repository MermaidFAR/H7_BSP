# Keep CubeMX regeneration and the ST-only build independent of the composite stack.
get_target_property(app_sources H7_BSP SOURCES)
list(FILTER app_sources EXCLUDE REGEX "/USB_DEVICE/")
set_property(TARGET H7_BSP PROPERTY SOURCES "${app_sources}")
get_target_property(app_libs H7_BSP LINK_LIBRARIES)
list(REMOVE_ITEM app_libs USB_Device_Library)
set_property(TARGET H7_BSP PROPERTY LINK_LIBRARIES "${app_libs}")
set_property(TARGET USB_Device_Library PROPERTY EXCLUDE_FROM_ALL TRUE)
target_compile_definitions(stm32cubemx INTERFACE H7_USB_USE_CHERRYUSB=1)

set(cherry "${CMAKE_SOURCE_DIR}/Third_Party/CherryUSB")
add_library(CherryUSB OBJECT
    ${cherry}/core/usbd_core.c
    ${cherry}/class/cdc/usbd_cdc_acm.c
    # Compiles class/msc/usbd_msc.c with the local removable-media adapter.
    cmake/cherryusb/msc_adapter.c
    ${cherry}/port/dwc2/usb_dc_dwc2.c
    ${cherry}/port/dwc2/usb_glue_st.c
    ${cherry}/osal/usb_osal_freertos.c)
target_include_directories(CherryUSB BEFORE PRIVATE
    ${cherry}/common ${cherry}/core ${cherry}/class/cdc
    ${cherry}/class/msc ${cherry}/port/dwc2)
target_include_directories(CherryUSB SYSTEM INTERFACE
    ${cherry} ${cherry}/common ${cherry}/class/cdc ${cherry}/class/msc ${cherry}/port/dwc2)
target_include_directories(CherryUSB PRIVATE User_File/BSP/USB cmake/cherryusb)
target_link_libraries(CherryUSB PRIVATE stm32cubemx)
# Only use ST glue's clock/delay. Cube owns IRQ vectors and the BSP owns MSP.
set_source_files_properties(${cherry}/port/dwc2/usb_glue_st.c PROPERTIES
    COMPILE_DEFINITIONS "OTG_HS_IRQHandler=Cherry_Unused_HS_IRQ;OTG_FS_IRQHandler=Cherry_Unused_FS_IRQ;usb_dc_low_level_init=Cherry_Unused_Init;usb_dc_low_level_deinit=Cherry_Unused_Deinit")
target_sources(H7_BSP PRIVATE User_File/BSP/USB/bsp_usb_cherry.cpp
    User_File/System/Storage/sys_virtual_fat.cpp)
target_link_libraries(H7_BSP CherryUSB)
