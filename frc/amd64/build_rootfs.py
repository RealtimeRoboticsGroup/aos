#!/usr/bin/python3
"""Builds the amd64 sysroot: a Debian bookworm root filesystem, as a tarball.

  ./build_rootfs.py

writes YYYY-MM-DD-bookworm-amd64-mmdebstrap.tar.zst in the current
directory.  No root needed: mmdebstrap builds it in a user namespace (sudo apt
install mmdebstrap uidmap zstd, once).  Then
compilers/buildify_debian_x86_image.py makes the sysroot from it, and its
registry module version.
"""

import datetime
import os
import shutil
import subprocess
import sys

COMPONENTS = "main contrib non-free non-free-firmware"

PACKAGES = [
    "libopencv-calib3d406",
    "libopencv-contrib406",
    "libopencv-core406",
    "libopencv-features2d406",
    "libopencv-flann406",
    "libopencv-highgui406",
    "libopencv-imgcodecs406",
    "libopencv-imgproc406",
    "libopencv-ml406",
    "libopencv-objdetect406",
    "libopencv-photo406",
    "libopencv-shape406",
    "libopencv-stitching406",
    "libopencv-superres406",
    "libopencv-video406",
    "libopencv-videoio406",
    "libopencv-videostab406",
    "libopencv-viz406",
    "libopencv-dev",
    "gstreamer1.0-dev",
    "libgl1-mesa-dev",
    "libv4l-dev",
    "libc6-dev",
    "libusb-dev",
    "libusb-1.0-0-dev",
    "libstdc++-12-dev",
    # The linker, whose search path buildify_debian_x86_image.py reads.
    "binutils",
    "libgstreamer-plugins-base1.0-dev",
    "libgstreamer-plugins-bad1.0-dev",
    # camera_streamer's pipeline: x264enc, rtph264pay and webrtcbin with its
    # nice, dtls and srtp, so it runs on x86 (in simulations, for the pages'
    # end-to-end tests) as on the Orin.
    "gstreamer1.0-plugins-good",
    "gstreamer1.0-plugins-bad",
    "gstreamer1.0-plugins-ugly",
    "gstreamer1.0-nice",
    # libdw, which libgstreamer links, needs it; Rust links it by its
    # unversioned name.
    "libbz2-dev",
    "libturbojpeg0-dev",
    "postgresql",
    "apache2",
    "ssh",
    "rsync",
    "xvfb",
    "libglib2.0-0",
    "gir1.2-gtk-3.0",
    "libgtk-3-dev",
    "librsvg2-common",
    "gvfs-libs",
    "gir1.2-pango-1.0",
]

# Left out of the tarball, relative to its root; shell globs.
REMOVED = [
    "usr/share/ca-certificates",
    "usr/src",
    # A recursive symlink.  Thanks NVIDIA.  Bazel can't take it.
    "usr/lib/mesa-diverted/libGL.so-master",
    "usr/bin/X11",
    # Nonprinting characters, which Bazel can't take.  Not useful anyway.
    "usr/lib/systemd/system/system-systemd*cryptsetup.slice",
    "usr/include/cub",
    "usr/include/nv",
    "usr/include/thrust",
    "usr/include/cuda",
    # Perl's man pages are named like Dpkg::Arch.3perl.gz, which Bazel can't
    # take, and no man page is any use in a sysroot.
    "usr/share/man",
    # Paths which differ from another only in case, which macOS's
    # case-insensitive filesystem can't hold both of.
    # buildify_debian_x86_image.py checks for more.  iptables' target
    # extensions' headers, next to the matches' (xt_DSCP.h, xt_dscp.h):
    "usr/include/linux/netfilter/xt_CONNMARK.h",
    "usr/include/linux/netfilter/xt_DSCP.h",
    "usr/include/linux/netfilter/xt_MARK.h",
    "usr/include/linux/netfilter/xt_RATEEST.h",
    "usr/include/linux/netfilter/xt_TCPMSS.h",
    "usr/include/linux/netfilter_ipv4/ipt_ECN.h",
    "usr/include/linux/netfilter_ipv4/ipt_TTL.h",
    "usr/include/linux/netfilter_ipv6/ip6t_HL.h",
    # A link to libcharls.so.2, which nothing links by this name.
    "usr/lib/x86_64-linux-gnu/libCharLS.so.2",
    # h2ph's headers, next to Sys::Hostname and Sys::Syslog, and perldiag,
    # next to Pod::*.
    "usr/lib/x86_64-linux-gnu/perl/5.*/sys",
    "usr/share/perl/5.*/pod",
    # libffi's Index.html and index.html, and the rest of the documentation.
    "usr/share/doc",
]


def main():
    missing = [
        tool for tool in ["mmdebstrap", "newuidmap", "zstd"]
        if shutil.which(tool) is None
    ]
    if missing:
        print("Missing",
              " ".join(missing) + "; install them with:",
              file=sys.stderr)
        print("  sudo apt install mmdebstrap uidmap zstd", file=sys.stderr)
        return 1

    tarball = datetime.date.today().strftime(
        f"{os.getcwd()}/%Y-%m-%d-bookworm-amd64-mmdebstrap.tar")

    subprocess.run(
        [
            "mmdebstrap",
            # Root in a user namespace, not on the host.
            "--mode=unshare",
            # Required and important, as debootstrap installs.
            "--variant=important",
            "--format=tar",
            "--include=" + ",".join(PACKAGES),
            f'--customize-hook=cd "$1" && rm -rf {" ".join(REMOVED)}',
            "bookworm",
            tarball,
            f"deb http://deb.debian.org/debian bookworm {COMPONENTS}",
            f"deb http://deb.debian.org/debian bookworm-updates {COMPONENTS}",
            f"deb http://deb.debian.org/debian-security bookworm-security {COMPONENTS}",
        ],
        check=True)

    subprocess.run(["zstd", "-T0", "-19", "--rm", "-f", tarball], check=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
