#!/bin/bash

set -e
set -u
set -o pipefail

export PYTHONDONTWRITEBYTECODE=1

readonly PYTHON_VER="@PYTHON_VER@"
readonly SHORT_VER="@SHORT_VER@"
readonly PYTHON_REPO_DIR="@PYTHON_REPO_DIR@"
readonly SYSROOT_DIR_NAME="@SYSROOT_DIR_NAME@"
readonly NCCL_DIR_NAME="@NCCL_DIR_NAME@"

# Detect RUNFILES_DIR if not set.
if [[ -z "${RUNFILES_DIR:-}" ]]; then
  if [[ "$PWD" == *.runfiles/* ]]; then
    export RUNFILES_DIR="${PWD%%.runfiles/*}.runfiles"
  fi
fi

# Locate the Python interpreter path.
find_python_interpreter() {
  # 1. Try to find in runfiles first
  if [[ -n "${RUNFILES_DIR:-}" ]]; then
    local path="${RUNFILES_DIR}/${PYTHON_REPO_DIR}"
    if [[ -d "${path}" ]]; then
      echo "${path}"
      return 0
    fi
  fi

  # 2. Try to find in PYTHONPATH next
  local paths="${PYTHONPATH:-}"
  for path in ${paths//:/ }; do
    if [[ "$path" == *.runfiles/${PYTHON_REPO_DIR} ]]; then
      if [[ -d "${path}" ]]; then
        echo "${path}"
        return 0
      fi
    fi
  done

  # 3. Fallback for bazel run where RUNFILES_DIR / PYTHONPATH might not be propagated
  local workspace_dir="${BUILD_WORKSPACE_DIRECTORY:-}"
  if [[ -z "${workspace_dir}" ]]; then
    if [[ -f "WORKSPACE" || -f "MODULE.bazel" ]]; then
      workspace_dir="."
    fi
  fi
  if [[ -n "${workspace_dir}" ]]; then
    local found_path
    found_path=$(find "${workspace_dir}/bazel-bin" -type d -name "${PYTHON_REPO_DIR}" -print -quit 2>/dev/null)
    if [[ -d "${found_path}" ]]; then
      echo "${found_path}"
      return 0
    fi
  fi

  return 1
}

BASE_PATH=$(find_python_interpreter)
if [[ -z "${BASE_PATH}" ]]; then
  echo "Could not find Python ${PYTHON_VER} base path." >&2
  exit 1
fi

PYTHON_BIN="${BASE_PATH}/bin/python3"

# Locate the sysroot directory
SYSROOT_DIR="${BASE_PATH}/../${SYSROOT_DIR_NAME}"

# Python's library path, passed to the loader below.  Not LD_LIBRARY_PATH,
# which stays exported if the caller's environment has it set.
PYTHON_LIBRARY_PATH="${BASE_PATH}/lib"
PYTHON_LIBRARY_PATH+=":${SYSROOT_DIR}/lib/x86_64-linux-gnu/"
PYTHON_LIBRARY_PATH+=":${SYSROOT_DIR}/usr/lib/x86_64-linux-gnu/"
PYTHON_LIBRARY_PATH+=":${SYSROOT_DIR}/usr/lib/"
PYTHON_LIBRARY_PATH+=":${SYSROOT_DIR}/usr/lib/x86_64-linux-gnu/gvfs/"

if [[ -e "${BASE_PATH}/../${NCCL_DIR_NAME}" ]]; then
  PYTHON_LIBRARY_PATH+=":${BASE_PATH}/../${NCCL_DIR_NAME}/site-packages/nvidia/nccl/lib/"
fi

# Locate the runfiles directory and find any bundled NVIDIA CUDA/cuDNN components.
RUNFILES_ROOT=""
if [[ -n "${RUNFILES_DIR:-}" && -d "${RUNFILES_DIR}" ]]; then
  RUNFILES_ROOT="${RUNFILES_DIR}"
elif [[ -d "${BASE_PATH}/.." ]]; then
  RUNFILES_ROOT=$(cd "${BASE_PATH}/.." && pwd)
fi

setup_cuda_environment() {
  if [[ -z "${RUNFILES_ROOT}" ]]; then
    return
  fi

  local cuda_data_dir=""
  shopt -s nullglob
  for dir in "${RUNFILES_ROOT}"/*nvidia_*; do
    local pkg_path="${dir}/site-packages/nvidia"
    if [[ -d "${pkg_path}" ]]; then
      for subpkg in "${pkg_path}"/*; do
        if [[ -d "${subpkg}" ]]; then
          if [[ -d "${subpkg}/lib" ]]; then
            PYTHON_LIBRARY_PATH="${subpkg}/lib:${PYTHON_LIBRARY_PATH}"
          fi
          if [[ -d "${subpkg}/bin" ]]; then
            PATH="${subpkg}/bin:${PATH}"
          fi
          if [[ -d "${subpkg}/nvvm/libdevice" ]]; then
            cuda_data_dir="${subpkg}"
          fi
        fi
      done
    fi
  done
  shopt -u nullglob

  # Configure XLA_FLAGS. Fall back to /usr/lib/cuda if no bundled libdevice is found.
  local current_xla_flags="${XLA_FLAGS:-}"
  local xla_data_dir="/usr/lib/cuda"
  if [[ -n "${cuda_data_dir}" ]]; then
    xla_data_dir="${cuda_data_dir}"
  fi

  local new_xla_flags=""
  for flag in ${current_xla_flags}; do
    if [[ "$flag" != --xla_gpu_cuda_data_dir=* ]]; then
      new_xla_flags="${new_xla_flags} ${flag}"
    fi
  done

  export XLA_FLAGS="--xla_gpu_cuda_data_dir=${xla_data_dir}${new_xla_flags}"
  export PATH
}

setup_cuda_environment

# Prevent Python from importing the host's installed packages.
readonly PYTHON_LINK="$(dirname "$0")/python3"
ln -sf "$PYTHON_BIN" "${PYTHON_LINK}"

# Run Python on the sysroot's dynamic loader, with the library path for
# Python alone.  Host programs (ln above, and whatever Python runs) must not
# see the sysroot's glibc: loading it on the host's loader aborts ("stack
# smashing detected") whenever the host's glibc is a different version.  The
# runtime carries the sysroot's glibc, so its loader is always there.
exec "${SYSROOT_DIR}/lib/x86_64-linux-gnu/ld-linux-x86-64.so.2" \
  --library-path "${PYTHON_LIBRARY_PATH}" \
  --argv0 "${PYTHON_LINK}" "${PYTHON_LINK}" "$@"
