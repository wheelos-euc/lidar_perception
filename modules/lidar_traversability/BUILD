load("@core//runtime:runtime.bzl", "runtime_module", "runtime_product")
load("@rules_cc//cc:defs.bzl", "cc_binary", "cc_library", "cc_test")
load("@rules_pkg//pkg:mappings.bzl", "pkg_attributes", "pkg_filegroup", "pkg_files", "strip_prefix")
load("@rules_python//python:defs.bzl", "py_test")

package(default_visibility = ["//visibility:public"])

cc_library(
    name = "patchwork_ground_segmenter",
    srcs = ["core/patchwork_ground_segmenter.cc"],
    hdrs = ["core/patchwork_ground_segmenter.h"],
    deps = ["@patchworkplusplus//:patchworkpp"],
)

cc_library(
    name = "visibility_coverage",
    srcs = ["core/visibility_coverage.cc"],
    hdrs = ["core/visibility_coverage.h"],
    deps = [
        ":patchwork_ground_segmenter",
        "//modules/lidar_fusion:terrain_surface",
    ],
)

cc_library(
    name = "curb_diagnostic",
    srcs = ["core/curb_diagnostic.cc"],
    hdrs = ["core/curb_diagnostic.h"],
    deps = [
        ":patchwork_ground_segmenter",
        "//modules/lidar_fusion:terrain_surface",
        "@eigen",
    ],
)

cc_library(
    name = "geometry_traversability",
    srcs = ["core/geometry_traversability.cc"],
    hdrs = ["core/geometry_traversability.h"],
    deps = [
        ":curb_diagnostic",
        ":patchwork_ground_segmenter",
        ":visibility_coverage",
        "//modules/lidar_fusion:terrain_surface",
        "//modules/lidar_fusion:terrain_traversability",
        "@eigen",
    ],
)

cc_library(
    name = "polar_boundary",
    srcs = ["core/polar_boundary.cc"],
    hdrs = ["core/polar_boundary.h"],
    deps = [":patchwork_ground_segmenter"],
)

cc_library(
    name = "diagnostic_adapter",
    srcs = ["component/diagnostic_adapter.cc"],
    hdrs = ["component/diagnostic_adapter.h"],
    deps = [
        ":geometry_traversability",
        ":polar_boundary",
        "//modules/lidar_traversability/proto:traversability_diagnostic_cc_proto",
        "@eigen",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
)

cc_library(
    name = "diagnostic_component",
    srcs = ["component/diagnostic_component.cc"],
    hdrs = ["component/diagnostic_component.h"],
    deps = [
        ":diagnostic_adapter",
        "@core//cyber",
    ],
    alwayslink = True,
)

cc_library(
    name = "localization_gravity_handler",
    srcs = ["component/localization_gravity_component.cc"],
    hdrs = ["component/localization_gravity_component.h"],
    deps = [
        "//modules/lidar_traversability/proto:traversability_diagnostic_cc_proto",
        "@core//cyber",
        "@eigen",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
    ],
    alwayslink = True,
)

cc_binary(
    name = "libtraversability_diagnostic_component.so",
    linkshared = True,
    linkstatic = False,
    deps = [":diagnostic_component"],
)

cc_binary(
    name = "liblocalization_gravity_component.so",
    linkshared = True,
    linkstatic = False,
    deps = [":localization_gravity_handler"],
)

runtime_module(
    name = "lidar_traversability",
    components = [
        ":liblocalization_gravity_component.so",
        ":libtraversability_diagnostic_component.so",
    ],
    files = {
        "@patchworkplusplus//:LICENSE": "share/lidar_traversability/licenses/Patchwork++/LICENSE",
    },
)

runtime_product(
    name = "diagnostic_runtime_test_layout",
    testonly = True,
    modules = [":lidar_traversability"],
    python_runtime = [],
)

sh_test(
    name = "diagnostic_runtime_layout_test",
    size = "medium",
    srcs = ["component/diagnostic_runtime_layout_test.sh"],
    args = [
        "$(location :diagnostic_runtime_test_layout)",
        "$(location :diagnostic_runtime_test_client)",
    ],
    data = [
        ":diagnostic_runtime_test_client",
        ":diagnostic_runtime_test_layout",
    ],
)

cc_binary(
    name = "diagnostic_runtime_test_client",
    testonly = True,
    srcs = ["component/diagnostic_runtime_test_client.cc"],
    deps = [
        "//modules/lidar_traversability/proto:traversability_diagnostic_cc_proto",
        "@core//cyber",
        "@wheelos_msgs//wheelos_msgs/localization_msgs:localization_cc_proto",
        "@wheelos_msgs//wheelos_msgs/sensor_msgs:pointcloud_cc_proto",
    ],
)

cc_test(
    name = "geometry_traversability_test",
    size = "small",
    srcs = ["core/geometry_traversability_test.cc"],
    deps = [
        ":geometry_traversability",
        ":polar_boundary",
        "@com_google_googletest//:gtest_main",
    ],
)

cc_test(
    name = "diagnostic_component_test",
    size = "small",
    srcs = ["component/diagnostic_component_test.cc"],
    deps = [
        ":diagnostic_component",
        ":localization_gravity_handler",
        "@com_google_googletest//:gtest",
        "@com_google_protobuf//:protobuf",
        "@core//cyber",
    ],
)

cc_binary(
    name = "patchwork_dataset_evaluator",
    srcs = ["tools/patchwork_dataset_evaluator.cc"],
    deps = [
        ":diagnostic_adapter",
        ":geometry_traversability",
        ":polar_boundary",
        "@com_github_nlohmann_json//:json",
    ],
)

py_test(
    name = "patchwork_dataset_evaluator_test",
    size = "small",
    srcs = [
        "tools/dataset_results_browser.py",
        "tools/export_dataset_viewer.py",
        "tools/patchwork_dataset_evaluator_test.py",
        "tools/run_dataset_evaluation.py",
    ],
    main = "tools/patchwork_dataset_evaluator_test.py",
    args = ["$(location :patchwork_dataset_evaluator)"],
    data = [":patchwork_dataset_evaluator"],
    imports = ["tools"],
)

pkg_files(
    name = "patchworkplusplus_license",
    srcs = ["@patchworkplusplus//:LICENSE"],
    prefix = "licenses/Patchwork++",
)

pkg_files(
    name = "diagnostic_component_library",
    srcs = [
        ":liblocalization_gravity_component.so",
        ":libtraversability_diagnostic_component.so",
    ],
    attributes = pkg_attributes(mode = "0755"),
    prefix = "lidar_traversability/lib",
    strip_prefix = strip_prefix.from_root("modules/lidar_traversability"),
)

pkg_filegroup(
    name = "package_files",
    srcs = [
        ":diagnostic_component_library",
        ":patchworkplusplus_license",
    ],
)
