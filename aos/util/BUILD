load("@aos//aos/flatbuffers:ts.bzl", "flatbuffer_ts_library")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//aos:flatbuffers.bzl", "cc_static_flatbuffer")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")
load("//tools/python:defs.bzl", "py_library", "py_test")
load("config_validator_macro.bzl", "config_validator_test")

package(
    default_applicable_licenses = ["//:license"],
    default_visibility = ["//visibility:public"],
)

config_validator_test(
    name = "config_validator_test",
    config = "//aos/testing/ping_pong:pingpong_config",
)

cc_library(
    name = "application_name",
    srcs = ["application_name.cc"] + select(
        {
            "@platforms//os:linux": ["application_name_linux.cc"],
            "@platforms//os:osx": ["application_name_darwin.cc"],
            "@platforms//os:windows": ["application_name_windows.cc"],
        },
        no_match_error = "aos/util:application_name has no GetProgramName() " +
                         "implementation for this platform.  Add one as " +
                         "application_name_<os>.cc.",
    ),
    hdrs = ["application_name.h"],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_test(
    name = "application_name_test",
    srcs = ["application_name_test.cc"],
    deps = [
        ":application_name",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "bitpacking",
    hdrs = [
        "bitpacking.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/types:span",
    ],
)

cc_library(
    name = "print_table",
    hdrs = [
        "print_table.h",
    ],
    visibility = ["//visibility:public"],
)

cc_test(
    name = "bitpacking_test",
    srcs = [
        "bitpacking_test.cc",
    ],
    deps = [
        ":bitpacking",
        "//aos/testing:googletest",
    ],
)

py_library(
    name = "py_trapezoid_profile",
    srcs = [
        "trapezoid_profile.py",
    ],
    deps = [
        ":python_init",
    ],
)

cc_library(
    name = "log_to_mcap_lib",
    srcs = ["log_to_mcap_lib.cc"],
    hdrs = ["log_to_mcap_lib.h"],
    implementation_deps = [
        ":clock_publisher",
        ":clock_timepoints_schema",
        ":mcap_logger",
        "//aos:configuration",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/strings",
    ],
    deps = [
        "//aos:configuration_fbs",
        "//aos/events/logging:log_reader",
    ],
)

cc_test(
    name = "log_to_mcap_lib_test",
    srcs = [
        "log_to_mcap_lib_test.cc",
    ],
    deps = [
        ":log_to_mcap_lib",
        "//aos:configuration_fbs",
        "//aos/testing:googletest",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/flags:reflection",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "log_to_mcap",
    srcs = ["log_to_mcap.cc"],
    deps = [
        ":log_to_mcap_lib",
        "//aos:init",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_library(
    name = "error_counter",
    hdrs = ["error_counter.h"],
    deps = [
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_test(
    name = "error_counter_test",
    srcs = ["error_counter_test.cc"],
    deps = [
        ":error_counter",
        "//aos:flatbuffers",
        "//aos/events:event_loop_fbs",
        "//aos/testing:googletest",
    ],
)

static_flatbuffer(
    name = "clock_timepoints_fbs",
    srcs = ["clock_timepoints.fbs"],
    deps = ["//aos:configuration_fbs"],
)

cc_static_flatbuffer(
    name = "clock_timepoints_schema",
    function = "aos::ClockTimepointsSchema",
    target = ":clock_timepoints_fbs_reflection_out",
)

cc_library(
    name = "clock_publisher",
    srcs = ["clock_publisher.cc"],
    hdrs = ["clock_publisher.h"],
    deps = [
        ":clock_timepoints_fbs",
        "//aos/events:simulated_event_loop",
    ],
)

static_flatbuffer(
    name = "log_conversion_metadata_fbs",
    srcs = ["log_conversion_metadata.fbs"],
)

cc_static_flatbuffer(
    name = "log_conversion_metadata_schema",
    function = "aos::LogConversionMetadataSchema",
    target = ":log_conversion_metadata_fbs_reflection_out",
)

static_flatbuffer(
    name = "live_metadata_fbs",
    srcs = ["live_metadata.fbs"],
)

cc_static_flatbuffer(
    name = "live_metadata_schema",
    function = "aos::LiveMetadataSchema",
    target = ":live_metadata_fbs_reflection_out",
)

cc_library(
    name = "mcap_logger",
    srcs = ["mcap_logger.cc"],
    hdrs = ["mcap_logger.h"],
    deps = [
        ":log_conversion_metadata_fbs",
        ":log_conversion_metadata_schema",
        "//aos:configuration_fbs",
        "//aos:configuration_schema",
        "//aos:fast_string_builder",
        "//aos:flatbuffer_utils",
        "//aos/events:event_loop",
        "@com_github_nlohmann_json//:json",
        "@lz4",
        "@lz4//:lz4_frame",
    ],
)

cc_binary(
    name = "generate_test_log",
    testonly = True,
    srcs = ["generate_test_log.cc"],
    data = ["//aos/testing/ping_pong:pingpong_config"],
    deps = [
        "//aos:configuration",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_writer",
        "//aos/logging:log_message_fbs",
        "//aos/testing:path",
        "//aos/testing/ping_pong:ping_lib",
        "//aos/testing/ping_pong:pong_lib",
    ],
)

py_test(
    name = "log_to_mcap_test",
    srcs = ["log_to_mcap_test.py"],
    args = [
        "--log_to_mcap",
        "$(location :log_to_mcap)",
        "--mcap",
        "$(location @com_github_foxglove_mcap_mcap//file)",
        "--generate_log",
        "$(location :generate_test_log)",
    ],
    data = [
        ":generate_test_log",
        ":log_to_mcap",
        "@com_github_foxglove_mcap_mcap//file",
    ],
    target_compatible_with = [
        "@platforms//os:linux",
        "@platforms//cpu:x86_64",
    ],
)

cc_test(
    name = "mcap_logger_test",
    srcs = ["mcap_logger_test.cc"],
    data = [
        "reflection_schema.json",
    ],
    deps = [
        ":mcap_logger",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/util:file",
        "@com_github_nlohmann_json//:json",
    ],
)

cc_library(
    name = "math",
    hdrs = ["math.h"],
    deps = [
        "@eigen",
    ],
)

cc_test(
    name = "math_test",
    srcs = ["math_test.cc"],
    deps = [
        ":math",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "death_test_log_implementation",
    hdrs = [
        "death_test_log_implementation.h",
    ],
    deps = [
        "//aos/logging",
    ],
)

cc_library(
    name = "phased_loop",
    srcs = [
        "phased_loop.cc",
    ],
    hdrs = [
        "phased_loop.h",
    ],
    deps = [
        "//aos/time",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_library(
    name = "log_interval",
    hdrs = [
        "log_interval.h",
    ],
    deps = [
        "//aos/logging",
        "//aos/time",
    ],
)

cc_library(
    name = "string_formatting",
    srcs = [
        "string_formatting.cc",
    ],
    hdrs = [
        "string_formatting.h",
    ],
    deps = [
        "@aos_flatbuffers//:flatbuffers",
    ],
)

cc_test(
    name = "string_formatting_test",
    srcs = ["string_formatting_test.cc"],
    deps = [
        ":string_formatting",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "trapezoid_profile",
    srcs = [
        "trapezoid_profile.cc",
    ],
    hdrs = [
        "trapezoid_profile.h",
    ],
    linkopts = select({
        "@platforms//os:windows": [],
        "//conditions:default": ["-lm"],
    }),
    deps = [
        "//aos/logging",
        "//aos/time",
        "@eigen",
    ],
)

cc_test(
    name = "trapezoid_profile_test",
    srcs = [
        "trapezoid_profile_test.cc",
    ],
    deps = [
        ":trapezoid_profile",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "wrapping_counter",
    srcs = [
        "wrapping_counter.cc",
    ],
    hdrs = [
        "wrapping_counter.h",
    ],
)

cc_test(
    name = "wrapping_counter_test",
    srcs = [
        "wrapping_counter_test.cc",
    ],
    deps = [
        ":wrapping_counter",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "compiler_memory_barrier",
    hdrs = [
        "compiler_memory_barrier.h",
    ],
)

cc_library(
    name = "global_factory",
    hdrs = [
        "global_factory.h",
    ],
)

cc_test(
    name = "global_factory_test",
    srcs = [
        "global_factory_test.cc",
    ],
    deps = [
        ":global_factory",
        "//aos/testing:googletest",
    ],
)

cc_test(
    name = "phased_loop_test",
    srcs = [
        "phased_loop_test.cc",
    ],
    deps = [
        ":phased_loop",
        "//aos/testing:googletest",
        "//aos/time",
    ],
)

cc_library(
    name = "file",
    srcs = [
        "file.cc",
    ] + select({
        "@platforms//os:windows": ["file_windows.cc"],
        "//conditions:default": ["file_unix.cc"],
    }),
    hdrs = [
        "file.h",
    ],
    deps = [
        "//aos:sanitizers",
        "//aos/scoped:scoped_fd",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/types:span",
    ],
)

cc_test(
    name = "file_test",
    size = "small",
    srcs = [
        "file_test.cc",
    ],
    deps = [
        ":file",
        "//aos:realtime",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
    ],
)

static_flatbuffer(
    name = "process_info_fbs",
    srcs = ["process_info.fbs"],
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "process_info_ts_fbs",
    srcs = ["process_info.fbs"],
    namespace = "aos.util",
    tables = [
        "ThreadState",
        "ThreadInfo",
        "ProcessInfo",
        "TopProcessesFbs",
    ],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "proc_stat",
    srcs = select({
        "@platforms//os:linux": ["proc_stat_linux.cc"],
        "@platforms//os:macos": ["proc_stat_darwin.cc"],
        "//conditions:default": [],
    }),
    hdrs = ["proc_stat.h"],
    target_compatible_with = select({
        "@platforms//os:linux": [],
        "@platforms//os:macos": [],
        "//conditions:default": ["@platforms//:incompatible"],
    }),
    visibility = ["//visibility:public"],
    deps = [
        "//aos/time",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/numeric:int128",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "top",
    srcs = ["top.cc"],
    hdrs = ["top.h"],
    deps = [
        ":proc_stat",
        ":process_info_fbs",
        "//aos/containers:ring_buffer",
        "//aos/events:event_loop",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_test(
    name = "top_test",
    srcs = ["top_test.cc"],
    data = [
        "//aos/testing/ping_pong:pingpong_config",
    ],
    flaky = True,
    deps = [
        ":top",
        "//aos/events:shm_event_loop",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:tmpdir",
    ],
)

cc_library(
    name = "scoped_pipe",
    srcs = ["scoped_pipe.cc"],
    hdrs = ["scoped_pipe.h"],
    deps = [
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/types:span",
    ],
)

cc_test(
    name = "scoped_pipe_test",
    srcs = ["scoped_pipe_test.cc"],
    deps = [
        ":scoped_pipe",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "crc32",
    srcs = ["crc32.cc"],
    hdrs = ["crc32.h"],
    deps = [
        "@com_google_absl//absl/types:span",
    ],
)

py_library(
    name = "python_init",
    srcs = ["__init__.py"],
    visibility = ["//visibility:public"],
    deps = ["//aos:python_init"],
)

cc_library(
    name = "threaded_queue",
    hdrs = [
        "threaded_queue.h",
        "threaded_queue_tmpl.h",
    ],
    deps = [
        "//aos:condition",
        "//aos/mutex",
    ],
)

cc_test(
    name = "threaded_queue_test",
    srcs = ["threaded_queue_test.cc"],
    deps = [
        ":threaded_queue",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "threaded_consumer",
    hdrs = [
        "threaded_consumer.h",
    ],
    deps = [
        "//aos:condition",
        "//aos:realtime",
        "//aos/containers:ring_buffer",
        "//aos/mutex",
    ],
)

cc_test(
    name = "threaded_consumer_test",
    srcs = ["threaded_consumer_test.cc"],
    deps = [
        ":threaded_consumer",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "foxglove_websocket_lib",
    srcs = ["foxglove_websocket_lib.cc"],
    hdrs = ["foxglove_websocket_lib.h"],
    target_compatible_with = select({
        "@platforms//os:windows": ["@platforms//:incompatible"],
        "//conditions:default": [],
    }),
    deps = [
        ":live_metadata_fbs",
        ":live_metadata_schema",
        ":mcap_logger",
        "//aos:configuration_fbs",
        "//aos:configuration_schema",
        "//aos/events:event_loop",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/log:die_if_null",
        "@com_google_absl//absl/strings",
        "@foxglove_ws_protocol",
    ],
)

cc_library(
    name = "config_validator",
    testonly = True,
    srcs = ["config_validator.cc"],
    deps = [
        ":config_validator_lib",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_googletest//:gtest",
    ],
    alwayslink = True,
)

cc_binary(
    name = "foxglove_websocket",
    srcs = ["foxglove_websocket.cc"],
    target_compatible_with = select({
        "@platforms//os:windows": ["@platforms//:incompatible"],
        "//conditions:default": [],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":foxglove_websocket_lib",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/flags:usage",
    ],
)

cc_library(
    name = "simulation_logger",
    srcs = ["simulation_logger.cc"],
    hdrs = ["simulation_logger.h"],
    deps = [
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_writer",
    ],
)

static_flatbuffer(
    name = "config_validator_config_fbs",
    srcs = ["config_validator_config.fbs"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "config_validator_lib",
    testonly = True,
    srcs = ["config_validator_lib.cc"],
    hdrs = ["config_validator_lib.h"],
    deps = [
        ":config_validator_config_fbs",
        ":simulation_logger",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/events/logging:log_writer",
        "//aos/network:message_bridge_client_fbs",
        "//aos/network:message_bridge_client_status",
        "//aos/network:message_bridge_server_fbs",
        "//aos/network:message_bridge_server_status",
        "//aos/network:timestamp_channel",
        "//aos/testing:tmpdir",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_googletest//:gtest",
    ],
)

cc_test(
    name = "config_validator_lib_test",
    srcs = ["config_validator_lib_test.cc"],
    data = [
        "//aos/util/test_data:multinode_common_logger",
        "//aos/util/test_data:multinode_extraneous_timestamp",
        "//aos/util/test_data:multinode_invalid_timestamp_logger_list",
        "//aos/util/test_data:multinode_no_logged_timestamps",
        "//aos/util/test_data:multinode_no_statistics",
        "//aos/util/test_data:multinode_small_statistics",
        "//aos/util/test_data:multinode_timestamp_typo",
        "//aos/util/test_data:valid_multinode_config",
        "//aos/util/test_data:valid_singlenode_config",
    ],
    deps = [
        ":config_validator_lib",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:path",
    ],
)

static_flatbuffer(
    name = "filesystem_fbs",
    srcs = ["filesystem.fbs"],
)

cc_static_flatbuffer(
    name = "filesystem_schema",
    function = "aos::util::FilesystemStatusSchema",
    target = ":filesystem_fbs_reflection_out",
)

cc_binary(
    name = "filesystem_monitor",
    srcs = ["filesystem_monitor.cc"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":filesystem_fbs",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "status",
    srcs = ["status.cc"],
    hdrs = ["status.h"],
    deps = [
        "//aos:macros",
        "//aos/containers:inlined_vector",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings:str_format",
        "@tl-expected//:tl-expected",
    ],
)

cc_test(
    name = "status_test",
    srcs = ["status_test.cc"],
    deps = [
        ":status",
        "//aos:realtime",
        "//aos:sanitizers",
        "//aos/testing:googletest",
        "//aos/testing:path",
    ],
)
