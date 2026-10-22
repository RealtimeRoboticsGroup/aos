load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")

# This is different from the normal setting of NDEBUG because NDEBUG splits
# dbg/fastbuild vs opt, vs this splits dbg vs fastbuild/opt.
config_setting(
    name = "aos_sync_debug",
    values = {
        "compilation_mode": "dbg",
    },
)

cc_library(
    name = "aos_sync",
    srcs = [
        "aos_sync.cc",
        "aos_sync_internal.h",
    ] + select({
        "@platforms//os:macos": [
            "aos_sync_darwin.cc",
            "aos_sync_portable.cc",
        ],
        "@platforms//os:windows": [
            "aos_sync_portable.cc",
            "aos_sync_windows.cc",
        ],
        "//conditions:default": [
            "aos_sync_linux.cc",
        ],
    }),
    hdrs = [
        "aos_sync.h",
    ],
    copts = select({
        ":aos_sync_debug": ["-DAOS_SYNC_DEBUG=1"],
        "//conditions:default": ["-DAOS_SYNC_DEBUG=0"],
    }),
    linkopts = select({
        "@platforms//os:windows": ["synchronization.lib"],
        "//conditions:default": ["-lpthread"],
    }),
    visibility = ["//visibility:public"],
    deps = [
        ":shm_observers",
        "//aos:macros",
        "//aos/time",
        "//aos/util:compiler_memory_barrier",
        "@com_google_absl//absl/base",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ] + select({
        # aos_sync_windows.cc uses aos::ScopedNotRealtime to bypass malloc checks in a couple of
        # spots.  Given that Windows will never be realtime, we just don't care enough to do
        # something else.  Make it conditional then.
        "@platforms//os:windows": [
            "//aos:realtime",
            "@com_google_absl//absl/container:flat_hash_map",
        ],
        "//conditions:default": [],
    }),
)

cc_library(
    name = "shm_mapping",
    srcs = [
        "shm_mapping.cc",
    ] + select({
        "@platforms//os:macos": ["shm_mapping_darwin.cc"],
        "@platforms//os:windows": ["shm_mapping_windows.cc"],
        "//conditions:default": ["shm_mapping_linux.cc"],
    }),
    hdrs = ["shm_mapping.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/util:file",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ] + select({
        "@platforms//os:windows": [":aos_sync"],
        "//conditions:default": [],
    }),
)

cc_test(
    name = "shm_mapping_test",
    srcs = ["shm_mapping_test.cc"],
    deps = [
        ":shm_mapping",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
    ],
)

cc_library(
    name = "thread_signal",
    srcs = select({
        "@platforms//os:linux": ["thread_signal_linux.cc"],
        "@platforms//os:macos": ["thread_signal_darwin.cc"],
        "@platforms//os:windows": ["thread_signal_windows.cc"],
    }),
    hdrs = ["thread_signal.h"],
    visibility = ["//visibility:public"],
    deps = [
        "//aos:realtime",
        "//aos/events:file_descriptor",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
    ],
)

cc_test(
    name = "thread_signal_test",
    srcs = ["thread_signal_test.cc"],
    deps = [
        ":thread_signal",
        "//aos/testing:googletest",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_test(
    name = "ipc_stress_test",
    srcs = [
        "ipc_stress_test.cc",
    ],
    tags = [
        "manual",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//aos/libc:aos_strsignal",
        "//aos/logging",
        "//aos/mutex",
        "//aos/testing:googletest",
        "//aos/testing:test_shm",
        "//aos/time",
    ],
)

cc_binary(
    name = "ipc_comparison",
    srcs = [
        "ipc_comparison.cc",
    ],
    linkopts = ["-lrt"],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":event",
        "//aos:condition",
        "//aos:init",
        "//aos/logging",
        "//aos/mutex",
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_library(
    name = "signalfd",
    srcs = select({
        "@platforms//os:linux": ["signalfd.cc"],
        "@platforms//os:macos": ["signalfd_darwin.cc"],
    }),
    hdrs = [
        "signalfd.h",
    ],
    target_compatible_with = select({
        "@platforms//os:linux": [],
        "@platforms//os:macos": [],
        "//conditions:default": ["@platforms//:incompatible"],
    }),
    visibility = ["//visibility:public"],
    deps = [
        "//aos:sanitizers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "signalfd_test",
    srcs = [
        "signalfd_test.cc",
    ],
    deps = [
        ":signalfd",
        "//aos/testing:googletest",
        "//aos/testing:test_logging",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "index32",
    srcs = ["index.cc"],
    hdrs = ["index.h"],
    defines = [
        "AOS_QUEUE_ATOMIC_SIZE=32",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":shm_observers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "index32_test",
    srcs = ["index_test.cc"],
    deps = [
        ":index32",
        "//aos/testing:googletest",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "index",
    srcs = ["index.cc"],
    hdrs = ["index.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":shm_observers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "index_test",
    srcs = ["index_test.cc"],
    deps = [
        ":index",
        "//aos/testing:googletest",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

# Define two versions of the lockless_queue library so that we can readily write tests
# which exercise both with and without AOS_IPC_LIB_LOCKLESS_QUEUE_HAS_ATOMIC_TIME_POINT.
# Having to define every target twice is a bit awkward, but the main alternative (using
# build settings + configuration transitions), while a bit more theoretically elegant, both
# tends to increase the size of the build graph more significantly and is just harder to
# actually comprehend/deal with.

cc_library(
    name = "lockless_queue",
    visibility = ["//visibility:public"],
    deps = select({
        "//tools/platforms/hardware:roborio": [":lockless_queue_no_atomic_times"],
        "//conditions:default": [":lockless_queue_atomic_times"],
    }),
)

[
    (
        cc_library(
            name = "lockless_queue" + suffix,
            srcs = [
                "lockless_queue.cc",
                "lockless_queue_memory.h",
                "robust_ownership_tracker.cc",
            ] + select({
                "@platforms//os:linux": ["robust_ownership_tracker_linux.cc"],
                "@platforms//os:macos": ["robust_ownership_tracker_darwin.cc"],
                "@platforms//os:windows": ["robust_ownership_tracker_windows.cc"],
            }),
            hdrs = [
                "lockless_queue.h",
                "robust_ownership_tracker.h",
            ],
            defines = ["AOS_IPC_LIB_LOCKLESS_QUEUE_HAS_ATOMIC_TIME_POINT"] if suffix != "_no_atomic_times" else [],
            deps = [
                ":aos_sync",
                ":data_alignment",
                ":index",
                ":thread_signal",
                "//aos:realtime",
                "//aos:uuid",
                "//aos/containers:ring_buffer",
                "//aos/events:context",
                "//aos/events:fetch_result",
                "//aos/time",
                "//aos/util:compiler_memory_barrier",
                "@com_google_absl//absl/flags:flag",
                "@com_google_absl//absl/log:absl_check",
                "@com_google_absl//absl/log:absl_log",
                "@com_google_absl//absl/strings",
                "@com_google_absl//absl/types:span",
            ] + select({
                "@platforms//os:linux": [
                    "//aos/util:proc_stat",
                ],
                "//conditions:default": [],
            }),
        ),
        cc_library(
            name = "multichannel_queue_racer" + suffix,
            testonly = True,
            srcs = [
                "multichannel_queue_racer.cc",
            ],
            hdrs = [
                "multichannel_queue_racer.h",
            ],
            # For the same reasons that we generally run this on the larger worker pools
            # we also find that we generally cannot as reliably trigger the expected race
            # conditions on our arm workers, so we disable certain aspects of the test in
            # that case.
            defines = select({
                "@platforms//cpu:x86_64": ["AOS_IPC_LIB_TEST_CAN_RELIABLY_TRIGGER_RACES"],
                "//conditions:default": [],
            }),
            deps = [
                ":lockless_queue" + suffix,
                "//aos/ipc_lib:event",
                "//aos/testing:googletest",
                "@com_google_absl//absl/log:absl_check",
                "@com_google_absl//absl/log:absl_log",
            ],
        ),
        cc_test(
            name = "multichannel_queue_racer_test" + suffix,
            srcs = ["multichannel_queue_racer_test.cc"],
            tags = ["no-remote-exec"],
            deps = [
                ":multichannel_queue_racer" + suffix,
                "//aos/testing:googletest",
            ],
        ),
        cc_library(
            name = "queue_racer" + suffix,
            testonly = True,
            srcs = [
                "queue_racer.cc",
            ],
            hdrs = [
                "queue_racer.h",
            ],
            deps = [
                ":event",
                ":lockless_queue" + suffix,
                "//aos/testing:googletest",
            ],
        ),
        cc_library(
            name = "lockless_queue_stepping" + suffix,
            testonly = True,
            srcs = [
                "lockless_queue_stepping.cc",
            ],
            hdrs = ["lockless_queue_stepping.h"],
            deps = [
                ":lockless_queue" + suffix,
                ":shm_observers",
                "//aos/libc:aos_strsignal",
                "//aos/testing:prevent_exit",
                "@com_google_googletest//:gtest",
            ],
        ),
        cc_test(
            name = "robust_ownership_tracker_test" + suffix,
            srcs = ["robust_ownership_tracker_test.cc"],
            deps = [
                ":lockless_queue" + suffix,
                "//aos/testing:googletest",
                "//aos/testing:test_child",
                "//aos/testing:test_shm",
            ],
        ),
        cc_library(
            name = "lockless_queue_test_utils" + suffix,
            testonly = True,
            srcs = ["lockless_queue_test_utils.cc"],
            hdrs = ["lockless_queue_test_utils.h"],
            deps = [
                ":event",
                ":lockless_queue" + suffix,
                ":thread_signal",
                "//aos:realtime",
                "//aos/events:aio",
                "//aos/testing:googletest",
            ],
        ),
        cc_test(
            name = "lockless_queue_test" + suffix,
            timeout = "eternal",
            srcs = ["lockless_queue_test.cc"],
            # We don't want all the signal handlers registered, otherwise we can't fork.
            # Also, start each of the different suffix at a different core
            args = ["--nobacktrace"] + (["--start_core_index=4"] if suffix != "_no_atomic_times" else ["--start_core_index=6"]),
            # For the same reasons that we generally run this on the larger worker pools
            # we also find that we generally cannot as reliably trigger certain expected race
            # conditions on our arm workers, so we disable certain aspects of the test in
            # that case.
            defines = select({
                "@platforms//cpu:x86_64": ["AOS_IPC_LIB_TEST_CAN_RELIABLY_TRIGGER_RACES"],
                "//conditions:default": [],
            }),
            shard_count = 10,
            deps = [
                ":event",
                ":lockless_queue" + suffix,
                ":lockless_queue_stepping" + suffix,
                ":lockless_queue_test_utils" + suffix,
                ":queue_racer" + suffix,
                ":thread_signal",
                "//aos/events:aio",
                "//aos/testing:googletest",
                "//aos/util:phased_loop",
            ],
        ),
        cc_test(
            name = "lockless_queue_wrap_test" + suffix,
            timeout = "eternal",
            srcs = ["lockless_queue_wrap_test.cc"],
            # We don't want all the signal handlers registered, otherwise we can't fork.
            # Also, start each of the different suffix at a different core
            args = ["--nobacktrace"] + (["--start_core_index=0"] if suffix != "_no_atomic_times" else ["--start_core_index=2"]),
            tags = ["very_slow_tests"],
            deps = [
                ":lockless_queue_test_utils" + suffix,
                ":queue_racer" + suffix,
                "//aos/containers:resizeable_buffer",
            ],
        ),
        cc_test(
            name = "lockless_queue_death_test" + suffix,
            srcs = ["lockless_queue_death_test.cc"],
            # We don't want all the signal handlers registered, otherwise we can't fork.
            args = ["--nobacktrace"],
            deps = [
                ":event",
                ":lockless_queue" + suffix,
                ":lockless_queue_stepping" + suffix,
                ":queue_racer" + suffix,
                ":shm_observers",
                ":thread_signal",
                "//aos/events:aio",
                "//aos/libc:aos_strsignal",
                "//aos/testing:googletest",
                "//aos/testing:prevent_exit",
                "//aos/testing:test_logging",
            ],
        ),
    )
    for suffix in [
        "_no_atomic_times",
        "_atomic_times",
    ]
]

cc_library(
    name = "queue_memory",
    hdrs = ["queue_memory.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":lockless_queue",
        "@com_google_absl//absl/types:span",
    ],
)

cc_library(
    name = "process_local_queue",
    srcs = ["process_local_queue.cc"] + select({
        "@platforms//os:macos": ["process_local_queue_darwin.cc"],
        "@platforms//os:windows": ["process_local_queue_windows.cc"],
        "//conditions:default": ["process_local_queue_linux.cc"],
    }),
    hdrs = [
        "process_local_queue.h",
        "process_local_queue_internal.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        ":aos_sync",
        ":lockless_queue",
        ":memory_mapped_queue",
        ":queue_memory",
        ":shm_mapping",
        "//aos:configuration",
        "@com_google_absl//absl/base:core_headers",
        "@com_google_absl//absl/base:no_destructor",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "process_local_queue_test",
    srcs = ["process_local_queue_test.cc"],
    deps = [
        ":lockless_queue",
        ":process_local_queue",
        "//aos:configuration",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "@com_google_googletest//:gtest",
    ],
)

cc_library(
    name = "memory_mapped_queue",
    srcs = ["memory_mapped_queue.cc"],
    hdrs = ["memory_mapped_queue.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":index",
        ":lockless_queue",
        ":queue_memory",
        ":shm_mapping",
        "//aos:configuration",
        "//aos/util:file",
        "@aos_flatbuffers//:flatbuffers",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/types:span",
    ],
)

cc_test(
    name = "memory_mapped_queue_test",
    srcs = ["memory_mapped_queue_test.cc"],
    deps = [
        ":lockless_queue",
        ":memory_mapped_queue",
        "//aos:configuration",
        "//aos:json_to_flatbuffer",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
        "@com_google_absl//absl/strings",
        "@com_google_googletest//:gtest",
    ],
)

cc_library(
    name = "data_alignment",
    hdrs = [
        "data_alignment.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_library(
    name = "latency_lib",
    srcs = ["latency_lib.cc"],
    hdrs = ["latency_lib.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        "//aos:realtime",
        "//aos/logging",
        "//aos/time",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_binary(
    name = "signal_stress",
    srcs = [
        "signal_stress.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":latency_lib",
        "//aos:init",
        "//aos/events:epoll",
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_binary(
    name = "futex_latency",
    srcs = [
        "futex_latency.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":latency_lib",
        "//aos:condition",
        "//aos:init",
        "//aos/mutex",
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_binary(
    name = "named_pipe_latency",
    srcs = [
        "named_pipe_latency.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":latency_lib",
        "//aos:init",
        "//aos/events:epoll",
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_binary(
    name = "eventfd_latency",
    srcs = [
        "eventfd_latency.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":latency_lib",
        "//aos:init",
        "//aos/events:epoll",
        "@com_google_absl//absl/flags:flag",
    ],
)

cc_binary(
    name = "print_lockless_queue_memory",
    srcs = [
        "print_lockless_queue_memory.cc",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    visibility = ["//visibility:public"],
    deps = [
        ":lockless_queue",
    ],
)

cc_library(
    name = "event",
    srcs = [
        "event.cc",
    ],
    hdrs = [
        "event.h",
    ],
    visibility = ["//visibility:public"],
    deps = [
        "//aos/ipc_lib:aos_sync",
        "//aos/time",
        "//aos/type_traits",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "aos_sync_test",
    srcs = [
        "aos_sync_test.cc",
    ] + select({
        # The OS_CLOCK_MACH_ABSOLUTE_TIME timeout units only exist here.
        "@platforms//os:osx": ["aos_sync_darwin_test.cc"],
        # The Windows-specific behavior (kernel-mutex-backed shared-memory
        # mutexes, the process-local futex/condition FATALs) only exists
        # there.
        "@platforms//os:windows": ["aos_sync_windows_test.cc"],
        "//conditions:default": [],
    }),
    deps = [
        ":aos_sync",
        ":shm_mapping",
        "//aos/testing:googletest",
        "//aos/testing:tmpdir",
    ],
)

cc_test(
    name = "event_test",
    srcs = [
        "event_test.cc",
    ],
    deps = [
        ":event",
        "//aos:realtime",
        "//aos/testing:googletest",
        "//aos/testing:test_logging",
        "//aos/testing:tmpdir",
        "//aos/time",
    ],
)

cc_library(
    name = "shm_observers",
    srcs = [
        "shm_observers.cc",
    ],
    hdrs = [
        "shm_observers.h",
    ],
    deps = [
        "//aos:macros",
    ],
)

cc_library(
    name = "shm_base",
    srcs = ["shm_base.cc"],
    hdrs = ["shm_base.h"],
    visibility = ["//visibility:public"],
    deps = [
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
    ],
)

cc_library(
    name = "memory_estimation",
    srcs = ["memory_estimation.cc"],
    hdrs = ["memory_estimation.h"],
    visibility = ["//visibility:public"],
    deps = [
        ":lockless_queue",
        ":memory_mapped_queue",
        "//aos:configuration",
        "//aos/events/logging:logfile_utils",
    ],
)

cc_test(
    name = "memory_estimation_test",
    srcs = ["memory_estimation_test.cc"],
    deps = [
        ":memory_estimation",
        "//aos:sanitizers",
        "//aos/testing:googletest",
        "@aos//aos:json_to_flatbuffer",
        "@com_google_googletest//:gtest",
    ],
)
