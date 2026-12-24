#pragma once

#include <cstdlib>
#include <iostream>

#define SWARM_CHECK(...)                                                                \
    do {                                                                                \
        if (!(__VA_ARGS__)) {                                                           \
            std::cerr << "CHECK failed: " #__VA_ARGS__ << " at " << __FILE__ << ":"    \
                      << __LINE__ << "\n";                                              \
            std::abort();                                                               \
        }                                                                               \
    } while (false)
