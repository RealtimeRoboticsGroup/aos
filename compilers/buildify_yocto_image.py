#!/usr/bin/python3

from __future__ import annotations
import sys
import unicodedata
import datetime
import glob
import os
import subprocess
from absl import app
from absl import flags

from rootfs_utils import scoped_tmpdir_tegraflash_rootfs, check_case_collisions, fix_sysroot_links, Filesystem, check_required_deps, check_buildifier, scoped_mount, generate_build_file, write_registry_overlay

FLAGS = flags.FLAGS

REQUIRED_DEPS = ["xfsprogs", "zstd"]

CUDA = "cuda-13.2"

# Paths which differ from another only in case, which macOS's
# case-insensitive filesystem can't hold both of; check_case_collisions
# checks for more.  Removed from the image before it's read, so the overlay
# leaves them out too.  iptables' target extensions' headers, next to the
# matches' (xt_DSCP.h, xt_dscp.h), and its plugins (libxt_DSCP.so,
# libxt_dscp.so):
CASE_COLLISIONS = [
    "usr/include/linux/netfilter/xt_CONNMARK.h",
    "usr/include/linux/netfilter/xt_DSCP.h",
    "usr/include/linux/netfilter/xt_MARK.h",
    "usr/include/linux/netfilter/xt_RATEEST.h",
    "usr/include/linux/netfilter/xt_TCPMSS.h",
    "usr/include/linux/netfilter_ipv4/ipt_ECN.h",
    "usr/include/linux/netfilter_ipv4/ipt_TTL.h",
    "usr/include/linux/netfilter_ipv6/ip6t_HL.h",
    "usr/lib/xtables",
]

# Left out of the sysroot.  Deleted after the image is read, since packages'
# pkg-config files are in usr/share, but before the overlay is written, so it
# leaves them out too, and before the links are checked, so a link into one of
# these dangles.
EXCLUDES = [
    "usr/share/ca-certificates",
    "home",
    "root",
    "usr/src",
    "usr/lib/mesa-diverted",
    "usr/bin/X11",
    "usr/lib/systemd/system/system-systemd*.slice",
    "dev",
    f"usr/local/{CUDA}/include/thrust",
    f"usr/local/{CUDA}/include/nv",
    f"usr/local/{CUDA}/include/cuda",
    f"usr/local/{CUDA}/include/cub",
    "usr/include/cub",
    "usr/include/nv",
    "usr/include/thrust",
    "usr/include/cuda",
    "usr/share",
]

# The trees the overlay's sysroot_files hands Bazel as directories.  lib is a
# link to usr/lib.
SYSROOT_TREES = ["usr/include", "usr/lib", "usr/local"]

# usr/lib/ssl-3/certs links to etc/ssl/certs, whose links point into
# usr/share/ca-certificates.  Nothing builds against them.
ALLOWED_DANGLING = ["usr/lib/ssl-3/certs"]


def do_package(partition):
    fix_sysroot_links(partition, SYSROOT_TREES, ALLOWED_DANGLING, ["sudo"])

    tarball = datetime.date.today().strftime(
        f"{os.getcwd()}/%Y-%m-%d-wrynose-arm64-nvidia-rootfs.tar")
    print(tarball, file=sys.stderr)

    subprocess.run([
        "sudo",
        "tar",
        "--sort=name",
        "--mtime=0",
        "--owner=0",
        "--group=0",
        "--numeric-owner",
        "-cf",
        tarball,
        ".",
    ],
                   cwd=partition,
                   check=True)
    check_case_collisions(tarball)

    # Most of the sysroot is CUDA and TensorRT libraries which only compress
    # well with a long window.  128 MiB is the largest window zstd decodes
    # without being told to.
    subprocess.run(
        ["zstd", "--rm", "-f", "-T0", "--ultra", "-21", "--long=27", tarball],
        check=True)

    subprocess.run(["sha256sum", tarball + ".zst"], check=True)


def main(argv):
    check_required_deps(REQUIRED_DEPS)

    if len(argv) != 2:
        print("Usage:", file=sys.stderr)
        print(" buildify_yocto_image /path/to/yocto", file=sys.stderr)
        return 1

    if argv[1][0] != '/':
        print("Path must be absolute", file=sys.stderr)
        return 1

    full_image = os.path.join(
        argv[1], "build/tmp/deploy/images/p3768-0000-p3767-0003",
        "demo-image-base-p3768-0000-p3767-0003.rootfs.tegraflash-tar.zst")

    if not check_buildifier():
        print(
            "ERROR: Need to have buildifier in the path.  Please resolve this.",
            file=sys.stderr)
        return 1

    if not os.path.exists(full_image):
        print("ERROR: Point to a valid image", file=sys.stderr)
        return 1

    with scoped_tmpdir_tegraflash_rootfs(full_image) as rootfs:
        with scoped_mount(rootfs) as partition:
            subprocess.run([
                "sudo", "cp", "/usr/bin/qemu-aarch64-static",
                f"{partition}/usr/bin/"
            ],
                           check=True)

            subprocess.run(["sudo", "chmod", "a+X", "-R", f"{partition}/"],
                           check=True)

            subprocess.run(["sudo", "rm", "-rf"] +
                           [f"{partition}/{path}" for path in CASE_COLLISIONS],
                           check=True)

            filesystem = Filesystem(
                partition,
                [
                    "sudo", "chroot", "--userspec=0:0", partition,
                    "qemu-aarch64-static", "/bin/bash"
                ],
            )

            subprocess.run(["sudo", "rm", "-rf"] + [
                path for exclude in EXCLUDES
                for path in glob.glob(f"{partition}/{exclude}")
            ],
                           check=True)
            filesystem.drop_deleted_files()

            packages_to_eval = [
                filesystem.packages['libglib-2.0-dev'],
                filesystem.packages['opencv-dev'],
                filesystem.packages['opencv'],
                filesystem.packages['tensorrt-core'],
                filesystem.packages['tensorrt-core-dev'],
                filesystem.packages['libz-dev'],
                filesystem.packages['libc6-dev'],
                filesystem.packages['xz-dev'],
                filesystem.packages['libstdc++-dev'],
                filesystem.packages['libffi-dev'],
                filesystem.packages['util-linux-dev'],
                filesystem.packages['libnpp-dev'],
                filesystem.packages['cuda-cudart-dev'],
                filesystem.packages['gstreamer1.0-dev'],
                filesystem.packages['orc-dev'],
                filesystem.packages['libgstrtp-1.0-0'],
                filesystem.packages['libpcre2-dev'],
                filesystem.packages['gstreamer1.0-plugins-bad-dev'],
                filesystem.packages['libjpeg-dev'],
            ]

            # TODO(austin): We will need to make new module versions each time we make a new sysroot.
            write_registry_overlay(
                "../registry/modules/arm64_debian_sysroot/2026.11.30",
                generate_build_file(filesystem, packages_to_eval,
                                    "orin_debian_rootfs.BUILD.template"))

            do_package(partition)


if __name__ == '__main__':
    app.run(main)
