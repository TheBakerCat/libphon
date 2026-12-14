/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once

#include <cstdio>
#include <cstdlib>
#include <functional>
#include <string>
#include <vector>

namespace phon::test {

struct TestCase {
    std::string name;
    std::function<void()> fn;
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> tests;
    return tests;
}

struct Registrar {
    Registrar(const char* name, std::function<void()> fn) {
        registry().push_back(TestCase{name, std::move(fn)});
    }
};

inline int& failure_count() {
    static int count = 0;
    return count;
}

inline void report_failure(const char* file, int line, const char* expr) {
    std::fprintf(stderr, "[FAIL] %s:%d: assertion failed: %s\n", file, line, expr);
    ++failure_count();
}

} // namespace phon::test

#define PHON_TEST(name) \
    static void test_fn_##name(); \
    static ::phon::test::Registrar reg_##name(#name, &test_fn_##name); \
    static void test_fn_##name()

#define PHON_CHECK(expr) \
    do { \
        if (!(expr)) { \
            ::phon::test::report_failure(__FILE__, __LINE__, #expr); \
        } \
    } while (false)

#define PHON_REQUIRE(expr) \
    do { \
        if (!(expr)) { \
            ::phon::test::report_failure(__FILE__, __LINE__, #expr); \
            return; \
        } \
    } while (false)
