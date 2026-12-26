set(fdb_root "${CMAKE_CURRENT_LIST_DIR}/../Third_Party/FlashDB")
add_library(FlashDB OBJECT
    ${fdb_root}/src/fdb.c
    ${fdb_root}/src/fdb_kvdb.c
    ${fdb_root}/src/fdb_tsdb.c
    ${fdb_root}/src/fdb_utils.c
    ${fdb_root}/src/fdb_read_cache.c
    ${fdb_root}/port/fal/src/fal.c
    ${fdb_root}/port/fal/src/fal_flash.c
    ${fdb_root}/port/fal/src/fal_partition.c
)
target_include_directories(FlashDB SYSTEM PUBLIC ${fdb_root}/inc ${fdb_root}/port/fal/inc)
target_include_directories(FlashDB PUBLIC ${CMAKE_CURRENT_LIST_DIR}/../User_File/System/Storage)
