# Shim BUILD overlaid onto ST's stm32h5xx-hal-driver repo (fetched in
# MODULE.bazel via new_git_repository — nothing from ST is vendored here).
# Repo layout: Inc/ and Src/ at the root — the same content that a STM32CubeH5
# package carries under Drivers/STM32H5xx_HAL_Driver/.
#
# ST's HAL is configured by a per-project stm32h5xx_hal_conf.h, so one
# cc_library is defined per firmware (host emulator, reference device),
# differing only in which hal_conf target supplies that header.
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
        # The implementer supplies its own hal_conf (the //:hal_conf_h533 dep).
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
    name = "host_emulator_h533_hal",
    srcs = _HAL_HDRS + _HAL_SRCS,
    hdrs = _HAL_HDRS,
    copts = _DISABLED_WARNINGS,
    deps = [
        "@@//host_emulator:hal_conf_h533",
        "@cmsis_core//:cmsis_core",
        "@cmsis_device_h5//:cmsis_device",
    ],
    strip_include_prefix = "Inc/",
    alwayslink = True,
    visibility = ["//visibility:public"],
)

cc_library(
    name = "reference_device_h533_hal",
    srcs = _HAL_HDRS + _HAL_SRCS,
    hdrs = _HAL_HDRS,
    copts = _DISABLED_WARNINGS,
    deps = [
        "@@//reference_device:hal_conf_h533",
        "@cmsis_core//:cmsis_core",
        "@cmsis_device_h5//:cmsis_device",
    ],
    strip_include_prefix = "Inc/",
    alwayslink = True,
    visibility = ["//visibility:public"],
)
