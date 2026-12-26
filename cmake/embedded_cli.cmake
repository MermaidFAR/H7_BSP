set(cli_root "${CMAKE_CURRENT_LIST_DIR}/../Third_Party/embedded-cli")
add_library(EmbeddedCLI OBJECT ${cli_root}/src/embedded_cli.c)
target_include_directories(EmbeddedCLI SYSTEM PUBLIC ${cli_root}/include)
# Compile out the upstream allocator fallback, scoped to this object only.
target_compile_options(EmbeddedCLI PRIVATE -include ${CMAKE_CURRENT_LIST_DIR}/embedded_cli_static.h)
