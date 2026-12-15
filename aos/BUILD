load("@aos//aos/flatbuffers:cc.bzl", "flatbuffer_cc_library")
load("@aos//aos/flatbuffers:python.bzl", "flatbuffer_py_library")
load("@aos//aos/flatbuffers:ts.bzl", "flatbuffer_ts_library")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("@rules_rust_bindgen//:defs.bzl", "rust_bindgen_library")
load("//aos:flatbuffers.bzl", "cc_static_flatbuffer")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")
load("//tools/build_rules:select.bzl", "compiler_select")
load("//tools/python:defs.bzl", "py_binary", "py_library")
load("//tools/rust:defs.bzl", "flatbuffer_rust_library", "rust_library")

package(default_applicable_licenses = ["//:license"])

exports_files(["aos_dump_autocomplete.sh"])

# Platform detection config_settings
config_setting(
    name = "os_none",
    constraint_values = ["@platforms//os:none"],
    visibility = ["//visibility:public"],
)

filegroup(
    name = "prime_binaries",
    srcs = [
        "//aos:aos_dump",
        "//aos:aos_dump_autocomplete.sh",
        "//aos:aos_send",
        "//aos/starter",
    ],
    visibility = ["//visibility:public"],
)

filegroup(
    name = "prime_start_binaries",
    srcs = [
        "//aos/events/logging:logger_main",
    ],
    visibility = ["//visibility:public"],
)

filegroup(
    name = "prime_binaries_stripped",
    srcs = [
        "//aos:aos_dump.stripped",
        "//aos:aos_dump_autocomplete.sh",
        "//aos:aos_send.stripped",
        "//aos/starter:starter_stripped",
    ],
    visibility = ["//visibility:public"],
)

filegroup(
    name = "prime_start_binaries_stripped",
    srcs = [
        "//aos/events/logging:logger_main.stripped",
    ],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "math",
    hdrs = [
        "commonmath.h",
    ],
    visibility = ["//visibility:public"],
)

py_library(
    name = "python_init",
    srcs = ["__init__.py"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "macros",
    hdrs = [
        "macros.h",
    ],
    defines = select({
        ":os_none": ["AOS_OS_NONE=1"],
        "//conditions:default": ["AOS_OS_NONE=0"],
    }),
    visibility = ["//visibility:public"],
)

cc_library(
    name = "gtest_prod",
    hdrs = [
        "gtest_prod.h",
    ],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "unique_malloc_ptr",
    hdrs = [
        "unique_malloc_ptr.h",
    ],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "condition",
    srcs = [
        "condition.cc",
    ],
    hdrs = [
        "condition.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/ipc_lib:aos_sync",
        "//aos/mutex",
        "//aos/time",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "condition_test",
    srcs = [
        "condition_test.cc",
    ],
    deps = [
        ":condition",
        ":die",
        "//aos/ipc_lib:aos_sync",
        "//aos/logging",
        "//aos/mutex",
        "//aos/testing:googletest",
        "//aos/testing:test_child",
        "//aos/testing:test_shm",
        "//aos/time",
    ],
)

cc_library(
    name = "die",
    srcs = [
        "die.cc",
    ],
    hdrs = [
        "die.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:macros",
        "//aos:realtime",
        "//aos/libc:aos_strerror",
    ],
)

cc_test(
    name = "die_test",
    srcs = [
        "die_test.cc",
    ],
    deps = [
        ":die",
        "//aos/testing:googletest",
    ],
)

cc_binary(
    name = "dump_rtprio",
    srcs = [
        "dump_rtprio.cc",
    ],
    # Dumps CPU affinity and scheduling state out of /proc and
    # sched_getaffinity(), which macOS doesn't have.
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//aos/time",
        "//aos/util:top",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "init",
    srcs = [
        "init.cc",
    ],
    hdrs = [
        "init.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":die",
        ":realtime",
        ":uuid",
        "//aos/ipc_lib:aos_sync",
        "//aos/logging",
        "@com_google_absl//absl/debugging:failure_signal_handler",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/flags:parse",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/log:flags",
        "@com_google_absl//absl/log:globals",
        "@com_google_absl//absl/log:initialize",
    ],
)

# Has its own main(), because gtest's calls InitGoogle.
cc_test(
    name = "init_embedded_test",
    srcs = ["init_embedded_test.cc"],
    deps = [
        ":init",
        "@com_google_absl//absl/log:absl_check",
    ],
)

# Its own main() too, so that a library thread can race main()'s InitGoogle().
cc_test(
    name = "init_embedded_during_init_google_test",
    srcs = ["init_embedded_during_init_google_test.cc"],
    deps = [
        ":init",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:globals",
    ],
)

# Its own main() too, since the hook is decided once per process.
cc_test(
    name = "init_embedded_no_malloc_hook_test",
    srcs = ["init_embedded_no_malloc_hook_test.cc"],
    deps = [
        ":init",
        ":realtime",
        ":sanitizers",
        "@com_google_googletest//:gtest",
    ],
)

# Its own main() too, so that the host can initialize logging first.
cc_test(
    name = "init_embedded_host_log_test",
    srcs = ["init_embedded_host_log_test.cc"],
    deps = [
        ":init",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:initialize",
    ],
)

rust_bindgen_library(
    name = "init_for_rust_rs",
    bindgen_flags = [
        "--allowlist-file=.*/init_for_rust.h",
        "--no-layout-tests",
        "--merge-extern-blocks",
        "--raw-line=#![allow(non_camel_case_types)]",
    ],
    cc_lib = ":init_for_rust",
    crate_name = "aos_init_for_rust",
    header = "init_for_rust.h",
    # merge_cc_lib_objects_into_rlib emits -lstatic= for every transitive linker
    # input, which cannot resolve the .lo thin archives that alwayslink targets
    # produce (absl/log:flags, among others).  Turning it off forwards cc_lib's
    # CcInfo instead, so consumers link it the normal way and don't need
    # link_deps.
    merge_cc_lib_objects_into_rlib = False,
    target_compatible_with = ["//tools/platforms/rust:has_support"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "init_for_rust",
    srcs = [
        "init_for_rust.cc",
    ],
    hdrs = [
        "init_for_rust.h",
    ],
    deps = [
        ":init",
        "//aos/ipc_lib:aos_sync",
        "//aos/logging",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:flags",
    ],
)

rust_library(
    name = "init_rs",
    srcs = ["init.rs"],
    crate_name = "aos_init",
    visibility = ["//visibility:public"],
    deps = [
        ":init_for_rust_rs",
        "@crate_index//:clap",
        "@crate_index//:env_logger",
    ],
)

rust_library(
    name = "test_init_rs",
    testonly = True,
    srcs = ["test_init.rs"],
    crate_name = "aos_test_init",
    link_deps = [
        "//aos/testing:tmpdir",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":init_rs",
        "//aos/testing:tmpdir_c_rs",
        "@crate_index//:env_logger",
    ],
)

cc_test(
    name = "stacktrace_test",
    srcs = [
        "stacktrace_test.cc",
    ],
    copts = ["-Wno-error=attributes"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":realtime",
        "//aos/testing:googletest",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "realtime",
    srcs = [
        "realtime.cc",
        "realtime_internal.h",
    ] + select({
        "@platforms//os:linux": ["realtime_linux.cc"],
        "@platforms//os:osx": [
            "realtime_darwin.cc",
            "realtime_fake_cpuset.cc",
        ],
        "@platforms//os:windows": [
            "realtime_fake_cpuset.cc",
            "realtime_windows.cc",
        ],
    }),
    hdrs = [
        "realtime.h",
    ],
    # The malloc hooks read a thread_local.  In a shared library, as in tests,
    # x86-64 reads one through __tls_get_addr by default, which after a dlopen()
    # of a library with TLS grows the thread's TLS with malloc() and free(),
    # landing back in the hooks until the stack runs out.  TLS descriptors read
    # it at a fixed offset when the library is loaded with the program, without
    # a call, and still let it be dlopen()ed, as Python does.  aarch64 uses
    # them already.
    copts = select({
        "//tools:x86_64_linux": ["-mtls-dialect=gnu2"],
        "//conditions:default": [],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":sanitizers",
        ":uuid",
        "@com_google_absl//absl/base",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/synchronization",
    ] + select({
        "@platforms//os:osx": ["//aos/ipc_lib:aos_sync"],
        "@platforms//os:windows": [
            "@microsoft_detours//:detours",
        ],
        "//conditions:default": [],
    }),
)

static_flatbuffer(
    name = "configuration_fbs",
    srcs = ["configuration.fbs"],
    visibility = ["//visibility:public"],
    deps = ["//aos/flatbuffers/reflection:reflection_fbs"],
)

cc_static_flatbuffer(
    name = "configuration_schema",
    function = "aos::ConfigurationSchema",
    target = ":configuration_fbs_reflection_out",
    visibility = ["//visibility:public"],
)

flatbuffer_ts_library(
    name = "configuration_ts_fbs",
    srcs = ["configuration.fbs"],
    include_reflection = True,
    namespace = "aos",
    tables = [
        "LoggerConfig",
        "Connection",
        "ReadMethod",
        "Channel",
        "Map",
        "SchedulingPolicy",
        "CgroupConfiguration",
        "Application",
        "ThreadConfiguration",
        "Node",
        "Configuration",
    ],
    visibility = ["//visibility:public"],
)

flatbuffer_rust_library(
    name = "configuration_rust_fbs",
    srcs = ["configuration.fbs"],
    crate_name = "aos_configuration_fbs",
    visibility = ["//visibility:public"],
)

flatbuffer_py_library(
    name = "configuration_fbs_py",
    src = "configuration.fbs",
    visibility = ["//visibility:public"],
    deps = ["//aos/flatbuffers/reflection:reflection_fbs_py_srcs"],
)

cc_library(
    name = "configuration",
    srcs = [
        "configuration.cc",
    ],
    hdrs = [
        "configuration.h",
    ],
    copts = compiler_select({
        "clang": [],
        "gcc": ["-Wno-missing-field-initializers"],
        "msvc": [],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":configuration_fbs",
        ":flatbuffer_merge",
        ":flatbuffers",
        ":json_to_flatbuffer",
        ":uuid",
        "//aos:macros",
        "//aos:unique_malloc_ptr",
        "//aos/ipc_lib:index",
        "//aos/network:team_number",
        "//aos/util:file",
        "//aos/util:status",
        "@com_google_absl//absl/container:btree",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/numeric:int128",
        "@com_google_absl//absl/strings",
    ],
)

rust_library(
    name = "configuration_rs",
    srcs = ["configuration.rs"],
    crate_name = "aos_configuration",
    link_deps = [
        "//aos/events:event_loop_c_lib",
    ],
    test_data = [
        "//aos/testdata:test_configs",
    ],
    test_deps = [
        "//aos/testing:path_rs",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":configuration_rust_fbs",
        ":flatbuffers_rs",
        "//aos/events:event_loop_c_rs",
        "@crate_index//:thiserror",
    ],
)

flatbuffer_ts_library(
    name = "json_to_flatbuffer_fbs_ts",
    srcs = ["json_to_flatbuffer.fbs"],
    namespace = "aos.testing",
    tables = [
        "BaseType",
        "NonConsecutive",
        "Location",
        "Map",
        "Application",
        "VectorOfStrings",
        "VectorOfVectorOfString",
        "Configuration",
        "FooStructNested",
        "FooStruct",
        "ScalarSweepStruct",
        "StructEnum",
    ],
    visibility = ["//aos:__subpackages__"],
)

flatbuffer_cc_library(
    name = "json_to_flatbuffer_fbs",
    srcs = ["json_to_flatbuffer.fbs"],
    gen_reflections = True,
    visibility = ["//aos:__subpackages__"],
)

flatbuffer_rust_library(
    name = "json_to_flatbuffer_rust_fbs",
    srcs = ["json_to_flatbuffer.fbs"],
    crate_name = "aos_json_to_flatbuffer_fbs",
    visibility = ["//aos:__subpackages__"],
)

cc_library(
    name = "flatbuffer_utils",
    srcs = ["flatbuffer_utils.cc"],
    hdrs = ["flatbuffer_utils.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:macros",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "json_tokenizer",
    srcs = ["json_tokenizer.cc"],
    hdrs = ["json_tokenizer.h"],
    deps = [
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "json_to_flatbuffer",
    srcs = [
        "flatbuffer_introspection.cc",
        "json_to_flatbuffer.cc",
    ],
    hdrs = ["json_to_flatbuffer.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":fast_string_builder",
        ":flatbuffer_utils",
        ":flatbuffers",
        ":json_tokenizer",
        "//aos:macros",
        "//aos/flatbuffers:builder",
        "//aos/util:file",
        "//aos/util:string_formatting",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_test(
    name = "json_to_flatbuffer_test",
    srcs = [
        "json_to_flatbuffer_test.cc",
    ],
    data = [
        ":json_to_flatbuffer_fbs_reflection_out",
        ":json_to_flatbuffer_test_spaces.json",
    ],
    deps = [
        ":flatbuffer_merge",
        ":json_to_flatbuffer",
        ":json_to_flatbuffer_fbs",
        "//aos/testing:googletest",
        "//aos/testing:path",
    ],
)

cc_test(
    name = "flatbuffer_introspection_test",
    srcs = [
        "flatbuffer_introspection_test.cc",
    ],
    data = [
        ":json_to_flatbuffer_fbs_reflection_out",
    ],
    deps = [
        ":json_to_flatbuffer",
        ":json_to_flatbuffer_fbs",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/util:file",
        "@aos_flatbuffers//:flatbuffers",
    ],
)

cc_library(
    name = "flatbuffer_merge",
    srcs = ["flatbuffer_merge.cc"],
    hdrs = ["flatbuffer_merge.h"],
    copts = compiler_select({
        "clang": ["-Wno-cast-align"],
        "gcc": ["-Wno-cast-align"],
        "msvc": [],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":flatbuffer_utils",
        ":flatbuffers",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "flatbuffer_merge_test",
    srcs = [
        "flatbuffer_merge_test.cc",
    ],
    deps = [
        ":flatbuffer_merge",
        ":json_to_flatbuffer",
        ":json_to_flatbuffer_fbs",
        ":realtime",
        "//aos:sanitizers",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "flatbuffers",
    srcs = [
        "flatbuffers.cc",
    ],
    hdrs = [
        "flatbuffers.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:macros",
        "//aos/containers:resizeable_buffer",
        "//aos/ipc_lib:data_alignment",
        "//aos/util:file",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/types:span",
    ] + select({
        "//tools:has_sanitizer": [":realtime"],
        "//conditions:default": [],
    }),
)

rust_library(
    name = "flatbuffers_rs",
    srcs = ["flatbuffers.rs"],
    crate_name = "aos_flatbuffers",
    test_deps = [
        ":json_to_flatbuffer_rust_fbs",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "@aos_flatbuffers//rust:flatbuffers",
    ],
)

cc_test(
    name = "configuration_test",
    srcs = [
        "configuration_test.cc",
    ],
    data = [
        "//aos/testdata:label_import_config",
        "//aos/testdata:repository_import_config",
        "//aos/testdata:test_configs",
        "//aos/testing/ping_pong:ping_fbs_reflection_out",
        "//aos/testing/ping_pong:pingpong_config",
        "//aos/testing/ping_pong:pong_fbs_reflection_out",
    ],
    deps = [
        ":configuration",
        ":realtime",
        "//aos/testing:flatbuffer_eq",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/testing:test_logging",
        "//aos/testing/ping_pong:ping_fbs",
    ],
)

cc_test(
    name = "configuration_collision_test",
    srcs = [
        "configuration.cc",
        "configuration.h",
        "configuration_collision_test.cc",
    ],
    copts = compiler_select({
        "clang": [],
        "gcc": ["-Wno-missing-field-initializers"],
        "msvc": [],
    }) + ["-DAOS_CONFIGURATION_TEST_COLLISION"],
    data = [
        "//aos/testdata:test_configs",
    ],
    deps = [
        ":configuration_fbs",
        ":flatbuffer_merge",
        ":flatbuffers",
        ":json_to_flatbuffer",
        ":uuid",
        "//aos:macros",
        "//aos:unique_malloc_ptr",
        "//aos/ipc_lib:index",
        "//aos/network:team_number",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//aos/util:file",
        "//aos/util:status",
        "@com_google_absl//absl/container:btree",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_binary(
    name = "config_flattener",
    srcs = [
        "config_flattener.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":configuration",
        ":init",
        "//aos/util:file",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "aos_cli_utils",
    srcs = [
        "aos_cli_utils.cc",
    ],
    hdrs = [
        "aos_cli_utils.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":configuration",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "//aos/events:simulated_event_loop",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "aos_dump",
    srcs = [
        "aos_dump.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":aos_cli_utils",
        ":configuration",
        ":json_to_flatbuffer",
        "//aos:init",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "aos_jitter",
    srcs = [
        "aos_jitter.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":aos_cli_utils",
        ":configuration",
        ":init",
        ":json_to_flatbuffer",
        ":realtime",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "aos_send",
    srcs = [
        "aos_send.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":aos_cli_utils",
        ":configuration",
        ":init",
        ":json_to_flatbuffer",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "aos_graph_nodes",
    srcs = [
        "aos_graph_nodes.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":configuration",
        ":json_to_flatbuffer",
        "//aos:init",
        "//aos/events:shm_event_loop",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "ftrace",
    srcs = [
        "ftrace.cc",
    ],
    hdrs = [
        "ftrace.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:macros",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/strings",
    ],
)

cc_library(
    name = "fast_string_builder",
    srcs = [
        "fast_string_builder.cc",
    ],
    hdrs = [
        "fast_string_builder.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
    ],
)

cc_test(
    name = "realtime_test",
    srcs = [
        "realtime_test.cc",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":init",
        ":realtime",
        "//aos:sanitizers",
        "@com_google_absl//absl/debugging:failure_signal_handler",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/synchronization",
        "@com_google_googletest//:gtest",
    ],
)

cc_test(
    name = "flatbuffers_test",
    srcs = [
        "flatbuffers_test.cc",
    ],
    deps = [
        ":flatbuffers",
        ":json_to_flatbuffer",
        ":json_to_flatbuffer_fbs",
        ":realtime",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

py_binary(
    name = "flatbuffers_static",
    srcs = ["flatbuffers_static.py"],
    visibility = ["//visibility:public"],
)

cc_library(
    name = "uuid",
    srcs = ["uuid.cc"],
    hdrs = ["uuid.h"],
    visibility = ["//visibility:public"],
    deps = [
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/types:span",
    ],
)

cc_test(
    name = "uuid_collision_test",
    timeout = "eternal",
    srcs = ["uuid_collision_test.cc"],
    shard_count = 2,
    deps = [
        ":uuid",
        "//aos/testing:googletest",
        "@com_google_absl//absl/container:btree",
    ],
)

cc_test(
    name = "uuid_test",
    srcs = ["uuid_test.cc"],
    deps = [
        ":uuid",
        "//aos/testing:googletest",
    ],
)

# Runs once per seed: UUID::Random() reads the seed the first time it is
# called, so a process only ever exercises one of them.  The two ways of asking
# for a seed, the flag and ${TEST_RANDOM_SEED}, are each covered once.
#
# Each binary runs a single test. The sequence test checks the first UUIDs a process
# generates, so it cannot share a binary with a test that generates its own.
SEQUENCE_ARG = "--gtest_filter=*MatchesCheckedInSequence*"

UNIQUENESS_ARG = "--gtest_filter=*StillUniqueAcrossThreads*"

[cc_test(
    name = "uuid_deterministic_test_%s" % name,
    srcs = ["uuid_deterministic_test.cc"],
    args = args,
    env = env,
    deps = [
        ":uuid",
        "//aos/testing:googletest",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
) for name, args, env in [
    (
        "seed_0",
        [
            "--deterministic_uuid_seed=0",
            SEQUENCE_ARG,
        ],
        {},
    ),
    (
        "seed_1",
        [
            "--deterministic_uuid_seed=1",
            SEQUENCE_ARG,
        ],
        {},
    ),
    (
        "seed_42_from_environment",
        [SEQUENCE_ARG],
        {"TEST_RANDOM_SEED": "42"},
    ),
    (
        "uniqueness",
        [
            "--deterministic_uuid_seed=0",
            UNIQUENESS_ARG,
        ],
        {},
    ),
]]

rust_library(
    name = "uuid_rs",
    srcs = ["uuid.rs"],
    crate_name = "aos_uuid",
    visibility = ["//visibility:public"],
    deps = [
        "@crate_index//:uuid",
    ],
)

cc_binary(
    name = "aos_graph_channels",
    srcs = [
        "aos_graph_channels.cc",
    ],
    deps = [
        ":json_to_flatbuffer",
        "//aos:configuration",
        "//aos:init",
        "//aos/events:simulated_event_loop",
        "//aos/events/logging:log_reader",
        "//aos/time",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "sha256",
    srcs = [
        "sha256.cc",
    ],
    hdrs = ["sha256.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/util:file",
        "@boringssl//:crypto",
        "@com_google_absl//absl/types:span",
    ],
)

cc_test(
    name = "sha256_test",
    srcs = ["sha256_test.cc"],
    deps = [
        ":sha256",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
    ],
)

rust_library(
    name = "aos_rs",
    srcs = ["aos.rs"],
    crate_name = "aos",
    visibility = ["//visibility:public"],
    deps = [
        ":configuration_rs",
        ":flatbuffers_rs",
        ":init_rs",
        ":uuid_rs",
        "//aos/events:event_loop_runtime",
        "//aos/events:shm_event_loop_rs",
        "//aos/events:simulated_event_loop_rs",
    ],
)

cc_library(
    name = "shared_span",
    hdrs = ["shared_span.h"],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/types:span",
    ],
)

cc_library(
    name = "sanitizers",
    hdrs = [
        "sanitizers.h",
    ],
    visibility = ["//:__subpackages__"],
)

py_library(
    name = "flatbuffers_py",
    srcs = ["flatbuffers.py"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/events:event_loop_c_py",
        "//aos/flatbuffers:flatpy",
    ],
)
