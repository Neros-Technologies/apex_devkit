# Shim BUILD overlaid onto ST's cmsis-device-g0 repo (fetched in MODULE.bazel).
# Repo layout: Include/ and Source/ at the root — the same content a
# STM32CubeG0 package carries under Drivers/CMSIS/Device/ST/STM32G0xx/.
#
# Headers only: the system_stm32g0xx.c each firmware needs lives in its own
# Core/Src (per-project clock config), matching ST's template model.
#
# Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.

load("@rules_cc//cc:cc_library.bzl", "cc_library")

cc_library(
    name = "cmsis_device",
    hdrs = glob(["Include/*.h"]),
    includes = ["Include"],
    deps = ["@cmsis_core//:cmsis_core"],
    visibility = ["//visibility:public"],
)
