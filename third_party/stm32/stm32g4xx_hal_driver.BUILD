# Shim BUILD overlaid onto ST's stm32g4xx-hal-driver repo (fetched in
# MODULE.bazel via new_git_repository — nothing from ST is vendored here).
# Repo layout: Inc/ and Src/ at the root — the same content that a STM32CubeG4
# package carries under Drivers/STM32G4xx_HAL_Driver/.
#
# Only the host emulator has a G4 (NUCLEO-G491RE) variant; the reference device
# builds for G0 and H5. So a single cc_library is defined, mirroring the G0 overlay's
# host_emulator_hal but pulling the G4 conf/headers/sources.
#
# Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.

load("@rules_cc//cc:cc_library.bzl", "cc_library")

_DISABLED_WARNINGS = [
    "-Wno-unused-parameter",
    "-Wno-redundant-decls",
    "-Wno-sign-compare",
    "-Wno-undef",
    "-Wno-implicit-function-declaration",
    "-Wno-switch-enum",
]

_HAL_HDRS = glob(
    [
        "Inc/*.h",
        "Inc/Legacy/*.h",
    ],
    exclude = [
        # The implementer supplies its own hal_conf (the //:hal_conf_g491 dep).
        "Inc/*_hal_conf_template.h",
    ],
)

_HAL_SRCS = glob(
    ["Src/**/*.c"],
    exclude = [
        "Src/**/*_template.c",
    ],
)

cc_library(
    name = "host_emulator_g491_hal",
    srcs = _HAL_HDRS + _HAL_SRCS,
    hdrs = _HAL_HDRS,
    copts = _DISABLED_WARNINGS,
    deps = [
        "@@//host_emulator:hal_conf_g491",
        "@cmsis_core//:cmsis_core",
        "@cmsis_device_g4//:cmsis_device",
    ],
    strip_include_prefix = "Inc/",
    alwayslink = True,
    visibility = ["//visibility:public"],
)
