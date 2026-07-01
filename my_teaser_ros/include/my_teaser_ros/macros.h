/**
 * @file macros.h
 * @brief 调试与信息输出宏定义（简化版，无计时宏）
 *
 * 提供两级日志：
 *   1. TEASER_INFO_MSG —— 始终输出到 stdout
 *   2. TEASER_DEBUG_* —— 仅在未定义 NDEBUG 时输出
 */

#pragma once

#include <iostream>

// ========== 始终启用的信息输出宏 ==========

#define TEASER_INFO_MSG(x)                                                                         \
  do {                                                                                             \
    std::cout << "[TEASER] " << x << std::endl;                                                    \
  } while (0)

// ========== 根据编译模式启用/禁用调试宏 ==========

#if defined(NDEBUG)
// Release 模式：调试宏变为空操作

#define TEASER_DEBUG_ERROR_MSG(x)                                                                  \
  do {                                                                                             \
  } while (0)
#define TEASER_DEBUG_INFO_MSG(x)                                                                   \
  do {                                                                                             \
  } while (0)

#else
// Debug 模式：启用调试输出

#define TEASER_DEBUG_ERROR_MSG(x)                                                                  \
  do {                                                                                             \
    std::cerr << "[TEASER ERROR] " << x << std::endl;                                              \
  } while (0)

#define TEASER_DEBUG_INFO_MSG(x)                                                                   \
  do {                                                                                             \
    std::cout << "[TEASER DEBUG] " << x << std::endl;                                              \
  } while (0)

#endif
