"""Hermetic CUDA toolchains for rules_cuda.

On Linux hosts, CUDA 13.2 comes from NVIDIA's redistributable archives
(`@cuda`, declared in MODULE.bazel), not the sysroots: the
same toolkit for x86 and the Orin. Its tools are resolved for the exec
platform; the headers and runtime are the target's. macOS hosts can't run
those, so for the Orin they run the Orin sysroot's own tools in a VM.

Compared to the old approach of stitching symlinks into a hermetic repo,
this keeps every input as a regular Bazel artifact, which is required for
remote execution to work.
"""

load("@platforms//host:constraints.bzl", "HOST_CONSTRAINTS")
load("@rules_cuda//cuda:defs.bzl", "cuda_toolchain", "cuda_toolchain_config_clang", "cuda_toolkit_info")
load("@rules_python//python:defs.bzl", "py_binary")
load(":synth_root.bzl", "synth_cuda_root")

package(default_visibility = ["//visibility:public"])

# Host-platform discriminator. The synth-root and vfkit-cache pieces
# only matter on macOS; Linux hosts use @cuda for the Orin, so we skip
# the entire VM build pipeline.
_HOST_IS_DARWIN = "@platforms//os:osx" in HOST_CONSTRAINTS

# ---------------------------------------------------------------------------
# Linux hosts, for any target with a GPU: CUDA 13.2 from @cuda, whose tools
# (x86_64 or sbsa) match the exec platform.
# ---------------------------------------------------------------------------

cuda_toolkit_info(
    name = "linux_toolkit_info",
    bin2c = "@cuda//:bin2c",
    fatbinary = "@cuda//:fatbinary",
    # rules_cuda derives --cuda-path from libdevice's grandparent.
    libdevice = "@cuda//:libdevice.10.bc",
    link_stub = "@cuda//:link.stub",
    nvlink = "@cuda//:nvlink",
    path = "",
    ptxas = "@cuda//:ptxas",
    # NVIDIA ships these tools for x86_64 and arm64 Linux only.  They get built
    # for the exec platform, which doesn't need a GPU to run them.
    target_compatible_with = ["@platforms//:incompatible"] if _HOST_IS_DARWIN else ["@platforms//os:linux"] + select({
        "@platforms//cpu:arm64": [],
        "@platforms//cpu:x86_64": [],
        "//conditions:default": ["@platforms//:incompatible"],
    }),
    version = "13.2",
)

cuda_toolchain_config_clang(
    name = "linux_clang_config",
    cuda_toolkit = ":linux_toolkit_info",
    # NVIDIA ships these tools for Linux only, and has nothing for targets
    # without a GPU.
    target_compatible_with = ["@platforms//:incompatible"] if _HOST_IS_DARWIN else ["//tools/platforms/gpu:nvidia"],
    toolchain_identifier = "clang",
)

cuda_toolchain(
    name = "linux_clang",
    compiler_files = [
        "@cuda//:nvcc_all_files",
        "@cuda//:nvvm_all_files",
    ],
    compiler_use_cc_toolchain = True,
    # NVIDIA ships these tools for Linux only, and has nothing for targets
    # without a GPU.
    target_compatible_with = ["@platforms//:incompatible"] if _HOST_IS_DARWIN else ["//tools/platforms/gpu:nvidia"],
    toolchain_config = ":linux_clang_config",
)

toolchain(
    name = "linux_clang_toolchain",
    exec_compatible_with = ["@platforms//os:linux"],
    target_compatible_with = [
        "@platforms//os:linux",
        "//tools/platforms/gpu:nvidia",
    ],
    target_settings = [
        "@rules_cuda//cuda:is_enabled",
        "@rules_cuda//cuda:compiler_is_clang",
    ],
    toolchain = ":linux_clang",
    toolchain_type = "@rules_cuda//cuda:toolchain_type",
)

# ---------------------------------------------------------------------------
# aarch64 on macOS hosts: the Yocto sysroot's own CUDA 13.2 tools, under
# /usr/local/cuda-13.2, run in a vfkit VM.
# ---------------------------------------------------------------------------

# Synthetic CUDA root used by the macOS aarch64 toolchain.
# `cuda_tool_wrapper.sh` is copied to `bin/{ptxas,fatbinary,nvlink,bin2c}`
# so clang's `--cuda-path=` (which rules_cuda derives from libdevice's
# location) resolves every tool back to a single wrapper that dispatches
# by basename: it spawns a one-shot vfkit microvm and runs the sysroot's
# aarch64 tool there.
synth_cuda_root(
    name = "aarch64_synth_root",
    bin2c = "synth_root/aarch64/bin/bin2c",
    cuda_root_subdir = "usr/local/cuda-13.2",
    fatbinary = "synth_root/aarch64/bin/fatbinary",
    libdevice = "synth_root/aarch64/nvvm/libdevice/libdevice.10.bc",
    nvlink = "synth_root/aarch64/bin/nvlink",
    out_subdir = "synth_root/aarch64",
    ptxas = "synth_root/aarch64/bin/ptxas",
    src_files = "@arm64_debian_sysroot//:cuda_root",
    target_compatible_with = [] if _HOST_IS_DARWIN else ["@platforms//:incompatible"],
    wrapper = "cuda_tool_wrapper.sh",
)

# ---------------------------------------------------------------------------
# vfkit boot artifacts. We pull Alpine's raw aarch64 netboot files from
# the mirror and assemble the kernel `Image` + repacked initramfs at
# build time. The mirror only carries Alpine's untouched bytes (rehosted
# via `tools/rehost.sh`); the assembly is fully deterministic from those
# inputs plus `tools/cuda/vm/init`.
# ---------------------------------------------------------------------------

# Alpine's kernel version, which its initramfs' modules are under. Bump
# alongside the Alpine pins in MODULE.bazel and keep tools/cuda/vm/init's
# EXPECTED_KERNEL_VERSION in sync.
_ALPINE_KERNEL_VERSION = "6.6.134-0-virt"

py_binary(
    name = "extract_kernel_image",
    srcs = ["vm/extract_kernel_image.py"],
    visibility = ["//visibility:private"],
)

py_binary(
    name = "repack_initramfs",
    srcs = ["vm/repack_initramfs.py"],
    visibility = ["//visibility:private"],
)

genrule(
    name = "vfkit_kernel_image",
    srcs = ["@alpine_aarch64_vmlinuz_virt//file:vmlinuz-virt"],
    outs = ["vm/_cache/Image"],
    cmd = "$(execpath :extract_kernel_image) --input $(execpath @alpine_aarch64_vmlinuz_virt//file:vmlinuz-virt) --output $@",
    target_compatible_with = [] if _HOST_IS_DARWIN else ["@platforms//:incompatible"],
    tools = [":extract_kernel_image"],
    visibility = ["//visibility:private"],
)

genrule(
    name = "vfkit_initramfs",
    srcs = [
        "@alpine_aarch64_initramfs_virt//file:initramfs-virt",
        "vm/init",
    ],
    outs = ["vm/_cache/initramfs-aos.cpio.gz"],
    cmd = " ".join([
        "$(execpath :repack_initramfs)",
        "--input $(execpath @alpine_aarch64_initramfs_virt//file:initramfs-virt)",
        "--init $(execpath vm/init)",
        "--kernel-version " + _ALPINE_KERNEL_VERSION,
        "--output $@",
    ]),
    target_compatible_with = [] if _HOST_IS_DARWIN else ["@platforms//:incompatible"],
    tools = [":repack_initramfs"],
    visibility = ["//visibility:private"],
)

filegroup(
    name = "vfkit_cache_files",
    srcs = [
        ":vfkit_initramfs",
        ":vfkit_kernel_image",
    ] if _HOST_IS_DARWIN else [],
    visibility = ["//visibility:private"],
)

filegroup(
    name = "aarch64_files",
    srcs = [
        ":aarch64_synth_root",
        ":vfkit_cache_files",
    ] if _HOST_IS_DARWIN else [],
)

cuda_toolkit_info(
    name = "aarch64_toolkit_info",
    bin2c = "synth_root/aarch64/bin/bin2c",
    fatbinary = "synth_root/aarch64/bin/fatbinary",
    # All paths resolve under the synthetic root: rules_cuda derives
    # `--cuda-path=` from libdevice's grandparent dir, and clang's CUDA
    # driver looks for bin/ptxas + bin/fatbinary alongside it. The
    # synth root symlinks include/ and nvvm/ back to the real sysroot
    # so headers and libdevice still come from CUDA 13.2.
    libdevice = "synth_root/aarch64/nvvm/libdevice/libdevice.10.bc",
    link_stub = "@rules_cuda//cuda/dummy:link.stub",
    nvlink = "synth_root/aarch64/bin/nvlink",
    path = "",
    ptxas = "synth_root/aarch64/bin/ptxas",
    version = "13.2",
)

cuda_toolchain_config_clang(
    name = "aarch64_clang_config",
    cuda_toolkit = ":aarch64_toolkit_info",
    toolchain_identifier = "clang",
)

cuda_toolchain(
    name = "aarch64_clang",
    compiler_files = [":aarch64_files"],
    compiler_use_cc_toolchain = True,
    toolchain_config = ":aarch64_clang_config",
)

toolchain(
    name = "aarch64_clang_toolchain",
    exec_compatible_with = ["@platforms//os:osx"],
    target_compatible_with = [
        "@platforms//cpu:arm64",
        "//tools/platforms/gpu:nvidia",
    ],
    target_settings = [
        "@rules_cuda//cuda:is_enabled",
        "@rules_cuda//cuda:compiler_is_clang",
    ],
    toolchain = ":aarch64_clang",
    toolchain_type = "@rules_cuda//cuda:toolchain_type",
)

# ---------------------------------------------------------------------------
# No-op toolchain for platforms without GPU (roborio, cortex-m, etc.)
# This allows toolchain resolution to succeed, and then target_compatible_with
# on CUDA targets will skip them during execution.
# ---------------------------------------------------------------------------

# Dummy libdevice for no-op toolchain (rules_cuda doesn't provide this)
exports_files(["dummy_libdevice.bc"])

cuda_toolkit_info(
    name = "no_gpu_toolkit_info",
    bin2c = "@rules_cuda//cuda/dummy:bin2c",
    fatbinary = "@rules_cuda//cuda/dummy:fatbinary",
    libdevice = ":dummy_libdevice.bc",
    link_stub = "@rules_cuda//cuda/dummy:link.stub",
    nvlink = "@rules_cuda//cuda/dummy:nvlink",
    path = "",
    ptxas = "@rules_cuda//cuda/dummy:ptxas",
    version = "0.0",
)

cuda_toolchain_config_clang(
    name = "no_gpu_clang_config",
    cuda_toolkit = ":no_gpu_toolkit_info",
    toolchain_identifier = "clang",
)

cuda_toolchain(
    name = "no_gpu_clang",
    compiler_files = [],
    compiler_use_cc_toolchain = True,
    toolchain_config = ":no_gpu_clang_config",
)

toolchain(
    name = "no_gpu_clang_toolchain",
    target_compatible_with = ["//tools/platforms/gpu:none"],
    target_settings = ["@rules_cuda//cuda:compiler_is_clang"],
    toolchain = ":no_gpu_clang",
    toolchain_type = "@rules_cuda//cuda:toolchain_type",
)
