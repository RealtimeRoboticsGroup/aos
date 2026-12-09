load("//tools/python:defs.bzl", "py_binary")

# Runs the host's ssh, scp and rsync.
py_binary(
    name = "downloader",
    srcs = [
        "downloader.py",
    ],
    main = "downloader.py",
    visibility = ["//visibility:public"],
)
