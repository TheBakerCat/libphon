// swift-tools-version: 5.9
// Copyright (c) 2026 Oleg Mishlanov
// SPDX-License-Identifier: BSD-3-Clause

import PackageDescription

let package = Package(
    name: "libphon",
    platforms: [
        .macOS(.v13),
        .iOS(.v16),
    ],
    products: [
        .library(
            name: "CPhon",
            targets: ["CPhon"]
        ),
    ],
    targets: [
        .target(
            name: "CPhon",
            path: ".",
            exclude: [
                "tests",
                "CMakeLists.txt",
                "cmake",
                "Dockerfile",
                "LICENSE",
                "README.md",
                "deps",
                ".github",
                ".gitlab-ci.yml",
            ],
            sources: ["src"],
            publicHeadersPath: "include/cphon",
            cSettings: [
                .headerSearchPath("deps/phon-proto/include"),
            ],
            cxxSettings: [
                .headerSearchPath("include"),
                .headerSearchPath("src"),
                .headerSearchPath("deps/phon-proto/include"),
            ]
        ),
    ],
    cLanguageStandard: .c11,
    cxxLanguageStandard: .cxx20
)
