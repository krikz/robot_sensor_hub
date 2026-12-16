// Версия прошивки. Версия протокола - в proto/rsh_messages.h.
#pragma once

#define FW_VERSION_MAJOR 3
#define FW_VERSION_MINOR 2
#define FW_VERSION_PATCH 0

// Короткий хэш коммита подставляет scripts/build_info.py; без git - ноль.
#ifndef FW_BUILD_ID
#define FW_BUILD_ID 0u
#endif
