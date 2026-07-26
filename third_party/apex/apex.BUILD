load("@rules_cc//cc:cc_library.bzl", "cc_library")

# Build overlay for the APEX protocol C library (Neros-Technologies/APEX).
#
# The apex repo is a bazel-free, Make-based portable C library that is shipped
# to external vendors. This BUILD file is supplied as an overlay (via
# new_git_repository's build_file in //MODULE.bazel) so the apex sources
# compile under Bazel without the apex repo itself carrying any bazel files.
#
# Copyright (c) 2026 Neros Technologies. MIT License — see LICENSE.
cc_library(
    name = "apex_lib",
    srcs = glob(["lib/src/*.c"]),
    hdrs = glob(["lib/include/**/*.h"]),
    includes = ["lib/include"],
    visibility = ["//visibility:public"],
)
