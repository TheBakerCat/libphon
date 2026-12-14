/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "test_framework.hpp"

#include <cstdio>

void link_protocol_tests();
void link_registry_sim_tests();
void link_ufw_ota_tests();
void link_c_api_tests();
void link_concurrency_stress_tests();
void link_phon_gatt_tests();
void link_v3_studio_and_sync_tests();
void link_sync_reconcile_tests();
void link_fuzz_parser_tests();

int main() {
    link_protocol_tests();
    link_registry_sim_tests();
    link_ufw_ota_tests();
    link_c_api_tests();
    link_concurrency_stress_tests();
    link_phon_gatt_tests();
    link_v3_studio_and_sync_tests();
    link_sync_reconcile_tests();
    link_fuzz_parser_tests();

    const auto& tests = phon::test::registry();
    std::printf("Running %zu phon_core unit test suites...\n", tests.size());
    size_t passed = 0;
    for (const auto& tc : tests) {
        const int before = phon::test::failure_count();
        tc.fn();
        if (phon::test::failure_count() == before) {
            ++passed;
            std::printf("  [PASS] %s\n", tc.name.c_str());
        } else {
            std::printf("  [FAIL] %s\n", tc.name.c_str());
        }
    }
    std::printf("Summary: %zu/%zu suites passed (%d failed assertions)\n",
                passed, tests.size(), phon::test::failure_count());
    return (phon::test::failure_count() == 0) ? 0 : 1;
}
