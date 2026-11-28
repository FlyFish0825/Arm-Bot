#pragma once

#include <Eigen/Core>
#include <cstdlib>
#include <iostream>

inline void require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        std::exit(EXIT_FAILURE);
    }
}

class NoEigenMalloc {
public:
    NoEigenMalloc() : previous_(Eigen::internal::is_malloc_allowed()) {
        Eigen::internal::set_is_malloc_allowed(false);
    }

    ~NoEigenMalloc() { Eigen::internal::set_is_malloc_allowed(previous_); }

    NoEigenMalloc(const NoEigenMalloc&) = delete;
    NoEigenMalloc& operator=(const NoEigenMalloc&) = delete;

private:
    bool previous_;
};
