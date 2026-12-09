load("@bazel_lib//lib:run_binary.bzl", "run_binary")
load("@rules_cc//cc:cc_binary.bzl", "cc_binary")
load("@rules_cc//cc:cc_library.bzl", "cc_library")
load("@rules_cc//cc:cc_test.bzl", "cc_test")
load("//aos:config.bzl", "aos_config")
load("//aos/flatbuffers:generate.bzl", "static_flatbuffer")
load("//tools/platforms:host_platform.bzl", "host_compatible_with")
load("//tools/python:defs.bzl", "py_binary", "py_library", "py_test")

package(default_visibility = ["//visibility:public"])

static_flatbuffer(
    name = "swerve_zeroing_fbs",
    srcs = ["swerve_zeroing.fbs"],
    visibility = ["//visibility:public"],
    deps = [
        "//frc/zeroing:constants_fbs",
    ],
)

static_flatbuffer(
    name = "swerve_drivetrain_joystick_goal_fbs",
    srcs = ["swerve_drivetrain_joystick_goal.fbs"],
)

static_flatbuffer(
    name = "swerve_drivetrain_goal_fbs",
    srcs = ["swerve_drivetrain_goal.fbs"],
    deps = [
        ":swerve_drivetrain_joystick_goal_fbs",
        "//frc/math:matrix_fbs",
    ],
)

static_flatbuffer(
    name = "swerve_drivetrain_status_fbs",
    srcs = ["swerve_drivetrain_status.fbs"],
    deps = ["//frc/control_loops:profiled_subsystem_fbs"],
)

static_flatbuffer(
    name = "swerve_drivetrain_output_fbs",
    srcs = ["swerve_drivetrain_output.fbs"],
    deps = ["//frc/control_loops:can_talonfx_fbs"],
)

static_flatbuffer(
    name = "swerve_drivetrain_can_position_fbs",
    srcs = ["swerve_drivetrain_can_position.fbs"],
    deps = ["//frc/control_loops:can_talonfx_fbs"],
)

static_flatbuffer(
    name = "swerve_drivetrain_position_fbs",
    srcs = ["swerve_drivetrain_position.fbs"],
    deps = ["//frc/control_loops:control_loops_fbs"],
)

py_binary(
    name = "simulation",
    srcs = [
        "simulation.py",
    ],
    deps = [
        "//frc/control_loops/python:controls",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//sympy",
    ],
)

cc_library(
    name = "swerve_control_loops",
    srcs = ["swerve_control_loops.cc"],
    hdrs = ["swerve_control_loops.h"],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":swerve_drivetrain_can_position_fbs",
        ":swerve_drivetrain_goal_fbs",
        ":swerve_drivetrain_output_fbs",
        ":swerve_drivetrain_position_fbs",
        ":swerve_drivetrain_status_fbs",
        ":swerve_zeroing_fbs",
        "//frc/control_loops:control_loop",
        "//frc/control_loops:static_zeroing_single_dof_profiled_subsystem",
        "//frc/zeroing:continuous_absolute_encoder",
    ],
)

cc_test(
    name = "swerve_control_test",
    srcs = ["swerve_control_test.cc"],
    data = [
        ":aos_config",
        "//frc/control_loops/swerve/test_module:rotation_json",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":swerve_control_loops",
        ":swerve_drivetrain_can_position_fbs",
        ":swerve_drivetrain_goal_fbs",
        ":swerve_drivetrain_output_fbs",
        ":swerve_drivetrain_position_fbs",
        ":swerve_drivetrain_status_fbs",
        "//aos/events:shm_event_loop",
        "//aos/testing:googletest",
        "//aos/testing:path",
        "//frc/control_loops:control_loop_test",
        "//frc/control_loops:state_feedback_loop",
        "//frc/control_loops:team_number_test_environment",
    ],
)

aos_config(
    name = "aos_config",
    src = "swerve.json",
    flatbuffers = [
        ":swerve_drivetrain_goal_fbs",
        ":swerve_drivetrain_output_fbs",
        ":swerve_drivetrain_position_fbs",
        ":swerve_drivetrain_can_position_fbs",
        ":swerve_drivetrain_status_fbs",
    ],
    target_compatible_with = ["@platforms//os:linux"],
    deps = ["//frc/input:aos_config"],
)

cc_library(
    name = "motors",
    hdrs = [
        "motors.h",
    ],
    deps = [
        "@symengine",
    ],
)

cc_binary(
    name = "generate_physics",
    srcs = [
        "generate_physics.cc",
    ],
    deps = [
        ":motors",
        "//aos:init",
        "//aos/util:file",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
        "@com_google_absl//absl/strings",
        "@com_google_absl//absl/strings:str_format",
        "@symengine",
    ],
)

run_binary(
    name = "dynamics_codegen_cc",
    outs = [
        "dynamics.cc",
        "dynamics.h",
        "dynamics.py",
        "dynamics_constants.py",
    ],
    args = [
        "--output_base=$(BINDIR)/" + ("" if repository_name() == "@" else "external/" + repository_name()[1:] + "/"),
        "--cc_output_path=$(location :dynamics.cc)",
        "--h_output_path=$(location :dynamics.h)",
        "--casadi_py_output_path=$(location :dynamics.py)",
        "--constants_output_path=$(location :dynamics_constants.py)",
    ],
    tool = ":generate_physics",
)

run_binary(
    name = "dynamics_codegen_nocaster",
    outs = [
        "nocaster_dynamics.py",
    ],
    args = [
        "--caster=0.0",
        "--output_base=$(BINDIR)/",
        "--casadi_py_output_path=$(location :nocaster_dynamics.py)",
    ],
    tool = ":generate_physics",
)

run_binary(
    name = "dynamics_codegen_bigcaster",
    outs = [
        "bigcaster_dynamics.py",
    ],
    args = [
        "--caster=0.05",
        "--output_base=$(BINDIR)/",
        "--casadi_py_output_path=$(location :bigcaster_dynamics.py)",
    ],
    tool = ":generate_physics",
)

cc_library(
    name = "eigen_dynamics",
    srcs = ["dynamics.cc"],
    hdrs = ["dynamics.h"],
    deps = [
        "@eigen",
    ],
)

py_library(
    name = "dynamics",
    srcs = [
        "bigcaster_dynamics.py",
        "dynamics.py",
        "nocaster_dynamics.py",
    ],
    deps = [
        "@pip_deps//casadi",
    ],
)

py_library(
    name = "jax_dynamics",
    srcs = [
        "dynamics_constants.py",
        "jax_dynamics.py",
    ],
    target_compatible_with = host_compatible_with(["@platforms//os:linux"]),
    deps = [
        "//frc/control_loops/python:controls",
        "@pip_deps//jax",
    ],
)

py_test(
    name = "physics_test_cpu",
    srcs = [
        "physics_test.py",
    ],
    data = [":cpp_dynamics.so"],
    env = {
        "JAX_PLATFORMS": "cpu",
    },
    main = "physics_test.py",
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = ["@platforms//cpu:x86_64"],
    deps = [
        ":casadi_velocity_mpc_lib",
        ":dynamics",
        ":jax_dynamics",
        ":physics_test_utils",
        "@pip_deps//absl_py",
        "@pip_deps//casadi",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_test(
    name = "physics_test_gpu",
    srcs = [
        "physics_test.py",
    ],
    data = [":cpp_dynamics.so"],
    env = {
        "JAX_PLATFORMS": "cuda",
        # JAX takes 75% of the GPU's memory up front by default, so a second
        # copy of this test on the GPU, like in another of CI's containers,
        # runs out.  Allocate as needed instead.
        "XLA_PYTHON_CLIENT_PREALLOCATE": "false",
    },
    main = "physics_test.py",
    tags = [
        # This needs a GPU, which means we need the GPU to be accessible inside
        # the container.  Rather than solve that right now, just run it under
        # linux-sandbox on the host which has a GPU already.
        "no-remote-exec",
    ],
    target_compatible_with = [
        "@platforms//cpu:x86_64",
        "//tools/platforms/gpu:nvidia",
    ],
    deps = [
        ":casadi_velocity_mpc_lib",
        ":dynamics",
        ":jax_dynamics",
        ":physics_test_utils",
        "@pip_deps//absl_py",
        "@pip_deps//casadi",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_binary(
    name = "casadi_velocity_mpc_lib",
    srcs = [
        "casadi_velocity_mpc_lib.py",
    ],
    deps = [
        ":dynamics",
        "@pip_deps//casadi",
        "@pip_deps//numpy",
    ],
)

py_binary(
    name = "casadi_velocity_mpc",
    srcs = [
        "casadi_velocity_mpc.py",
    ],
    deps = [
        ":casadi_velocity_mpc_lib",
        "@pip_deps//absl_py",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_binary(
    name = "experience_collector",
    srcs = [
        "experience_collector.py",
    ],
    target_compatible_with = host_compatible_with(["@platforms//os:linux"]),
    deps = [
        ":casadi_velocity_mpc_lib",
        ":jax_dynamics",
        "//frc/control_loops/swerve/velocity_controller:physics",
        "@pip_deps//absl_py",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
        "@pip_deps//tensorflow",
    ],
)

py_binary(
    name = "multi_experience_collector",
    srcs = ["multi_experience_collector.py"],
    data = [":experience_collector"],
    target_compatible_with = host_compatible_with(["@platforms//os:linux"]),
    deps = [
        "@pip_deps//absl_py",
    ],
)

py_library(
    name = "physics_test_utils",
    srcs = [
        "physics_test_utils.py",
    ],
    deps = [
        ":dynamics",
        "@pip_deps//casadi",
        "@pip_deps//numpy",
    ],
)

py_binary(
    name = "physics_debug",
    srcs = [
        "physics_debug.py",
    ],
    deps = [
        ":physics_test_utils",
        "@pip_deps//matplotlib",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_binary(
    name = "debug_fatrop",
    srcs = [
        "debug_fatrop.py",
    ],
    deps = [
        "@pip_deps//casadi",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_binary(
    name = "smooth_function_graph",
    srcs = [
        "smooth_function_graph.py",
    ],
    deps = [
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
        "@pip_deps//scipy",
    ],
)

py_binary(
    name = "multi_casadi_velocity_mpc",
    srcs = ["multi_casadi_velocity_mpc.py"],
    data = [":casadi_velocity_mpc"],
    deps = [
        ":dynamics",
        "@pip_deps//absl_py",
        "@pip_deps//matplotlib",
        "@pip_deps//numpy",
        "@pip_deps//pygobject",
    ],
)

cc_binary(
    name = "cpp_dynamics.so",
    # Just use the python dynamics directly if you want them; this is just for testing.
    testonly = True,
    srcs = ["dynamics_python_bindings.cc"],
    linkshared = True,
    target_compatible_with = ["@platforms//os:linux"],
    deps = [
        ":eigen_dynamics",
        "//third_party/python",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "linearization_utils",
    hdrs = ["linearization_utils.h"],
    deps = ["//frc/control_loops:jacobian"],
)

cc_library(
    name = "linearized_controller",
    srcs = ["linearized_controller.cc"],
    hdrs = ["linearized_controller.h"],
    deps = [
        ":eigen_dynamics",
        ":linearization_utils",
        "//frc/control_loops:c2d",
        "//frc/control_loops:dlqr",
        "//frc/control_loops:jacobian",
        "@com_google_absl//absl/flags:flag",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "linearized_controller_test",
    srcs = ["linearized_controller_test.cc"],
    deps = [
        ":linearized_controller",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "auto_diff_jacobian",
    hdrs = ["auto_diff_jacobian.h"],
    deps = [
        "@ceres-solver//:ceres",
    ],
)

cc_test(
    name = "auto_diff_jacobian_test",
    srcs = ["auto_diff_jacobian_test.cc"],
    deps = [
        ":auto_diff_jacobian",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "simplified_dynamics",
    hdrs = ["simplified_dynamics.h"],
    deps = [
        ":auto_diff_jacobian",
        ":eigen_dynamics",
        ":linearization_utils",
        ":motors",
        "//aos/util:math",
        "@com_google_absl//absl/log:absl_check",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_test(
    name = "simplified_dynamics_test",
    srcs = ["simplified_dynamics_test.cc"],
    deps = [
        ":simplified_dynamics",
        "//aos/testing:googletest",
        "//aos/time",
        "//frc/control_loops:jacobian",
        "@com_google_absl//absl/log:absl_log",
    ],
)

cc_library(
    name = "inverse_kinematics",
    hdrs = ["inverse_kinematics.h"],
    deps = [
        ":simplified_dynamics",
        "//aos/util:math",
    ],
)

cc_test(
    name = "inverse_kinematics_test",
    srcs = ["inverse_kinematics_test.cc"],
    deps = [
        ":inverse_kinematics",
        "//aos/testing:googletest",
    ],
)

cc_library(
    name = "naive_estimator",
    srcs = ["naive_estimator.cc"],
    hdrs = ["naive_estimator.h"],
    deps = [
        ":simplified_dynamics",
        ":swerve_drivetrain_can_position_fbs",
        ":swerve_drivetrain_position_fbs",
        ":swerve_drivetrain_status_fbs",
        ":swerve_zeroing_fbs",
        "//frc/math:flatbuffers_matrix",
        "//frc/zeroing:continuous_absolute_encoder",
    ],
)
