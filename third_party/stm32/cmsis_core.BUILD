# Shim BUILD overlaid onto ST's cmsis-core repo (fetched in MODULE.bazel).
# Repo layout mirrors a Cube package's Drivers/CMSIS/: Core/Include holds the
# Cortex-M core headers (core_cm7.h, cmsis_gcc.h, ...).
#
# Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.

load("@rules_cc//cc:cc_library.bzl", "cc_library")

cc_library(
    name = "cmsis_core",
    hdrs = glob(["Core/Include/*.h"]),
    includes = ["Core/Include"],
    visibility = ["//visibility:public"],
)
