load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_halide//:halide.bzl", "halide_library")
load("//aos:flatbuffers.bzl", "cc_static_flatbuffer")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")
load("//tools:cuda_library.bzl", "cuda_library")
load("//tools/build_rules:select.bzl", "cpu_select")

exports_files(["orin_irq_config.json"])

halide_library(
    name = "ycbcr",
    src = "crcv_generator.cc",
    args = "rows=1088 cols=1456 ystride=2048 cbcrstride=3840",
    function = "ycbcr",
    visibility = ["//visibility:public"],
)

halide_library(
    name = "resize_normalize",
    src = "resize_generator.cc",
    args = "input_rows=1304 input_cols=1600 output_rows=416 output_cols=512 output_stride=212992 input_start_row=0 input_start_col=64",
    function = "resize_normalize",
    visibility = ["//visibility:public"],
)

halide_library(
    name = "ycbcr422",
    src = "crcv_generator.cc",
    args = "rows=1088 cols=1456 ystride=1536 cbcrstride=1536",
    function = "ycbcr422",
    visibility = ["//visibility:public"],
)

cc_library(
    name = "cuda",
    srcs = [
        "cuda.cc",
    ],
    hdrs = [
        "cuda.h",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "//tools/platforms/gpu:nvidia",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//third_party:cudart",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@cuda//:cub",
        "@cuda//:libcudacxx",
        "@cuda//:thrust",
    ],
)

cuda_library(
    name = "threshold",
    srcs = [
        "threshold.cc",
    ] + cpu_select({
        "arm64": [
            "neon_threshold.cc",
        ],
        "else": [
            "fatal_neon_threshold.cc",
        ],
    }),
    hdrs = [
        "apriltag_types.h",
        "threshold.h",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":cuda",
        "//aos/time",
        "//frc/vision:vision_fbs",
    ],
)

cc_test(
    name = "resize_normalize_test",
    srcs = [
        "resize_normalize_test.cc",
    ],
    data = [
        "@coral_image_thriftycam_2025//file:image.bfbs",
    ],
    deps = [
        ":resize_normalize",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//frc/vision:vision_fbs",
        "@bazel_tools//tools/cpp/runfiles",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "simd_threshold_test",
    srcs = [
        "threshold_test.cc",
    ],
    data = [
        "@orin_capture_24_04_side//file",
    ],
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = [
        "//tools/platforms/gpu:nvidia",
        "@platforms//cpu:arm64",
    ],
    deps = [
        ":threshold",
        "//aos:flatbuffer_merge",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//frc/vision:vision_fbs",
        "//third_party/apriltag",
    ],
)

cuda_library(
    name = "apriltag",
    srcs = [
        "apriltag.cc",
        "apriltag_detect.cc",
        "labeling_allegretti_2019_BKE.cc",
        "line_fit_filter.cc",
        "points.cc",
    ],
    hdrs = [
        "apriltag.h",
        "cuda.h",
        "gpu_image.h",
        "labeling_allegretti_2019_BKE.h",
        "line_fit_filter.h",
        "points.h",
        "transform_output_iterator.h",
    ],
    copts = [
        "-Wno-pass-failed",
        #"-DCUB_DETAIL_DEBUG_ENABLE_LOG=1",
        #"-DDEBUG=1",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":cuda",
        ":threshold",
        "//aos/time",
        "//frc/vision:calibration_fbs",
        "//frc/vision:vision_fbs",
        "//third_party:cudart",
        "//third_party/apriltag",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@cuda//:cub",
        "@cuda//:libcudacxx",
        "@cuda//:thrust",
    ],
)

cuda_library(
    name = "cuda_april_tag_test_lib",
    testonly = True,
    srcs = ["cuda_april_tag_test.cc"],
    deps = [
        ":apriltag",
        ":ycbcr",
        "//aos:flatbuffer_merge",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:random_seed",
        "//frc/vision:vision_fbs",
        "//third_party:opencv",
        "//third_party/apriltag",
        "@bazel_tools//tools/cpp/runfiles",
        "@com_google_absl//absl/flags:reflection",
    ],
    alwayslink = True,
)

cc_test(
    name = "cuda_april_tag_test",
    data = [
        "@apriltag_test_bfbs_images",
        "@orin_capture_24_04//file",
        "@orin_capture_24_04_side//file",
        "@orin_image_apriltag//file",
        "@orin_large_image_apriltag//file",
    ],
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = ["//tools/platforms/gpu:nvidia"],
    deps = [":cuda_april_tag_test_lib"],
)

cuda_library(
    name = "apriltag_benchmark_lib",
    srcs = ["apriltag_benchmark.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":apriltag",
        ":cuda",
        "//aos:init",
        "//aos:json_to_flatbuffer",
        "//aos/time",
        "//frc/vision:camera_constants_fbs",
        "//frc/vision:vision_fbs",
        "//third_party:cudart",
        "//third_party/apriltag",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
        "@cuda//:cub",
        "@cuda//:libcudacxx",
        "@cuda//:thrust",
    ],
    alwayslink = True,
)

cc_binary(
    name = "apriltag_benchmark",
    target_compatible_with = ["@platforms//os:linux"],
    deps = [":apriltag_benchmark_lib"],
)

cc_binary(
    name = "apriltag_corpus_extract",
    srcs = ["apriltag_corpus_extract.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//aos:configuration",
        "//aos:flatbuffer_merge",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/util:file",
        "//frc/vision:camera_constants_fbs",
        "//frc/vision:vision_fbs",
        "//third_party:libturbojpeg",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
    ],
)

cuda_library(
    name = "output_iterator_test_lib",
    testonly = True,
    srcs = ["output_iterator_test.cc"],
    deps = [
        ":apriltag",
        "//aos/testing:googletest",
        "//aos/testing:random_seed",
    ],
    alwayslink = True,
)

cc_test(
    name = "output_iterator_test",
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = ["//tools/platforms/gpu:nvidia"],
    deps = [":output_iterator_test_lib"],
)

cuda_library(
    name = "points_test_lib",
    testonly = True,
    srcs = ["points_test.cc"],
    deps = [
        ":apriltag",
        "//aos/testing:googletest",
        "//aos/testing:random_seed",
    ],
    alwayslink = True,
)

cc_test(
    name = "points_test",
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = ["//tools/platforms/gpu:nvidia"],
    deps = [":points_test_lib"],
)

cc_binary(
    name = "argus_camera",
    srcs = [
        "argus_camera.cc",
    ],
    target_compatible_with = [
        "@platforms//cpu:arm64",
        "@platforms//os:linux",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//aos/util:file",
        "//frc/orin:ycbcr",
        "//frc/orin:ycbcr422",
        "//frc/vision:vision_fbs",
        "@arm64_debian_sysroot//:argus",
        "@arm64_debian_sysroot//:egl",
        "@arm64_debian_sysroot//:eglstream",
        "@arm64_debian_sysroot//:nvbufsurface",
    ],
)

cuda_library(
    name = "gpu_apriltag_lib",
    srcs = ["gpu_apriltag.cc"],
    hdrs = ["gpu_apriltag.h"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":apriltag",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//frc/constants:constants_sender_lib",
        "//frc/vision:calibration_fbs",
        "//frc/vision:target_map_fbs",
        "//frc/vision/camera:cuda_camera_image_callback",
        "//frc/vision/util:vision_util_lib",
        "//third_party:opencv",
    ],
)

static_flatbuffer(
    name = "hardware_stats_fbs",
    srcs = ["hardware_stats.fbs"],
    visibility = ["//visibility:public"],
)

cc_static_flatbuffer(
    name = "hardware_stats_schema",
    function = "aos::util::HardwareStatsSchema",
    target = ":hardware_stats_fbs_reflection_out",
)

cc_binary(
    name = "hardware_monitor",
    srcs = ["hardware_monitor.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":hardware_stats_fbs",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_binary(
    name = "argus_monitor",
    srcs = [
        "argus_monitor.cc",
    ],
    target_compatible_with = ["@platforms//cpu:arm64"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:aos_cli_utils",
        "//aos:init",
        "//aos/events:shm_event_loop",
    ],
)

cc_binary(
    name = "localizer_logger",
    srcs = [
        "localizer_logger.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:configuration",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//aos/events/logging:log_writer",
        "//aos/events/logging:snappy_encoder",
        "//aos/logging:log_namer",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cuda_library(
    name = "undistort_test_lib",
    testonly = True,
    srcs = ["undistort_test.cc"],
    deps = [
        ":apriltag",
        ":gpu_apriltag_lib",
        "//aos:init",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//frc/vision:calibration_fbs",
        "//frc/vision/util:charuco_lib",
    ],
    alwayslink = True,
)

cc_test(
    name = "undistort_test",
    data = [
        "//frc/vision/test_calib_files",
    ],
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [":undistort_test_lib"],
)

halide_library(
    name = "ToGreyscaleAndDecimateHalide",
    src = "april_generator.cc",
    args = "rows=720 cols=1280",
    function = "decimate_generator",
    visibility = ["//visibility:public"],
)

halide_library(
    name = "ThresholdHalide",
    src = "april_generator.cc",
    args = "rows=360 cols=640",
    function = "threshold_generator",
    visibility = ["//visibility:public"],
)
