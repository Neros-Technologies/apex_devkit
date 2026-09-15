# Shim BUILD overlaid onto ST's cmsis-device-g4 repo (fetched in MODULE.bazel).
# Repo layout: Include/ and Source/ at the root — the same content a
# STM32CubeG4 package carries under Drivers/CMSIS/Device/ST/STM32G4xx/.
#
# Headers only, mirroring cmsis_device_g0.BUILD: the per-project clock config in
# system_stm32g4xx.c and the startup_stm32g491xx.s vector table are vendored in
# the firmware's own Core_g4/ (matching ST's template model and the G0 side).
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
