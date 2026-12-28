#pragma once

#include <stdexcept>
#include <string>

// Unlike assert(), these checks run even when the compiler defines NDEBUG.
#define CORE_CHECK(condition) \
    do { \
        if (!(condition)) { \
            throw std::runtime_error(std::string(__FILE__) + ":" + std::to_string(__LINE__) + \
                                     " check failed: " #condition); \
        } \
    } while (false)
