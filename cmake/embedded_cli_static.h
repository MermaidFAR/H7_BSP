/** @file embedded_cli_static.h @author zzm @brief Reject creation without caller storage. */
#ifndef EMBEDDED_CLI_STATIC_H
#define EMBEDDED_CLI_STATIC_H
#include <stdlib.h>
#define malloc(size) ((void) (size), NULL)
#define free(ptr) ((void) (ptr))
#endif
