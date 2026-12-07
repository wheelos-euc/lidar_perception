load("@com_google_protobuf//bazel:cc_proto_library.bzl", "cc_proto_library")
load("@com_google_protobuf//bazel:proto_library.bzl", "proto_library")

package(default_visibility = ["//visibility:public"])

proto_library(
    name = "traversability_diagnostic_proto",
    srcs = ["traversability_diagnostic.proto"],
    deps = ["@wheelos_msgs//wheelos_msgs/basic_msgs:header_proto"],
)

cc_proto_library(
    name = "traversability_diagnostic_cc_proto",
    deps = [":traversability_diagnostic_proto"],
)
