"""Build a synthetic CUDA toolkit root that mirrors a real CUDA install,
redirecting the tools in `bin/` through a wrapper script.

Clang's CUDA driver hard-codes the layout of `--cuda-path`: include/
must live next to nvvm/libdevice/ next to bin/ptxas next to
bin/fatbinary. We can't move any of those around, but we can substitute
`bin/ptxas`, `bin/fatbinary`, `bin/nvlink`, and `bin/bin2c` with copies
of a wrapper. The macOS path does this so it can intercept every tool
invocation and run it in a vfkit VM.
"""

# Tools we want to intercept, by the basename clang invokes.
_INTERCEPTED_TOOLS = ["bin2c", "fatbinary", "nvlink", "ptxas"]

def _synth_cuda_root_impl(ctx):
    cuda_root = ctx.attr.cuda_root_subdir

    outputs = []

    # The four host tools clang invokes from `<cuda-path>/bin/`. Each
    # gets a copy of the wrapper that dispatches by `basename "$0"`.
    declared_outputs = {
        "bin/bin2c": ctx.outputs.bin2c,
        "bin/fatbinary": ctx.outputs.fatbinary,
        "bin/nvlink": ctx.outputs.nvlink,
        "bin/ptxas": ctx.outputs.ptxas,
        "nvvm/libdevice/libdevice.10.bc": ctx.outputs.libdevice,
    }

    wrapper = ctx.file.wrapper

    for tool_name in _INTERCEPTED_TOOLS:
        out = declared_outputs["bin/" + tool_name]
        ctx.actions.run_shell(
            inputs = [wrapper],
            outputs = [out],
            command = "cp {src} {dst} && chmod +x {dst}".format(
                src = wrapper.path,
                dst = out.path,
            ),
            mnemonic = "SynthCudaWrapper",
        )
        outputs.append(out)

    intercepted_paths = {
        "{}/bin/{}".format(cuda_root, tool_name): True
        for tool_name in _INTERCEPTED_TOOLS
    }
    libdevice_rel = "nvvm/libdevice/libdevice.10.bc"

    # `f.short_path` is `<repo-relative path>` for files in this repo
    # and `../<repo_name>/<repo-relative path>` for external repos, so
    # we search for the cuda_root prefix anywhere in the path and take
    # whatever follows it as the relative path inside the synth root.
    needle = "/" + cuda_root + "/"
    for f in ctx.files.src_files:
        sp = f.short_path
        if sp.startswith(cuda_root + "/"):
            rel = sp[len(cuda_root) + 1:]
        elif needle in sp:
            rel = sp.split(needle, 1)[1]
        else:
            continue
        if "{}/{}".format(cuda_root, rel) in intercepted_paths:
            continue
        if rel == libdevice_rel:
            # Use the declared output so cuda_toolkit_info(libdevice=...)
            # can address it by label.
            ctx.actions.symlink(output = ctx.outputs.libdevice, target_file = f)
            outputs.append(ctx.outputs.libdevice)
            continue
        out = ctx.actions.declare_file("{}/{}".format(ctx.attr.out_subdir, rel))
        ctx.actions.symlink(output = out, target_file = f)
        outputs.append(out)

    return [DefaultInfo(files = depset(outputs), runfiles = ctx.runfiles(files = outputs))]

synth_cuda_root = rule(
    implementation = _synth_cuda_root_impl,
    doc = "Mirror a CUDA toolkit dir, replacing its tools with a wrapper.",
    attrs = {
        "bin2c": attr.output(mandatory = True),
        "cuda_root_subdir": attr.string(
            mandatory = True,
            doc = "Path under src_files's repo that holds the CUDA root, e.g. `usr/local/cuda-13.2`.",
        ),
        "fatbinary": attr.output(mandatory = True),
        "libdevice": attr.output(mandatory = True),
        "nvlink": attr.output(mandatory = True),
        "out_subdir": attr.string(
            mandatory = True,
            doc = "Subdirectory (relative to this package) for the synthetic root's symlink-only outputs.",
        ),
        # Declared as `attr.output` so cuda_toolkit_info can address each
        # file by label and get the actual generated File (with a
        # bazel-out path), instead of a non-existent source label.
        "ptxas": attr.output(mandatory = True),
        "src_files": attr.label(
            mandatory = True,
            doc = "Filegroup providing every file under the source CUDA toolkit root.",
        ),
        "wrapper": attr.label(
            allow_single_file = True,
            mandatory = True,
            doc = "The wrapper script copied into bin/{ptxas,fatbinary,nvlink,bin2c}.",
        ),
    },
)
