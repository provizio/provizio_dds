#!/usr/bin/env bash
# Copyright 2026 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Sets up a Python venv with provizio_dds 1.10.1 installed from the
# matching GitHub tag, ready to be used as the wire-interop reference by
# `cross_version_compat_test.py`.
#
# The 1.10.1 wheel ships its own Fast-DDS 2.14.x runtime alongside its
# Python bindings, so the venv is fully self-contained: no system Fast-DDS
# install required, no environment changes leaking back to the caller.
#
# Usage:
#   setup_legacy_provizio_dds_venv.sh [VENV_DIR]
#
# VENV_DIR defaults to ${TMPDIR:-/tmp}/provizio_dds_1_10_1_venv. The script
# is idempotent: if the venv already exists and the install marker file is
# present, it exits 0 without reinstalling. Pass --force to force a
# reinstall.

set -euo pipefail

LEGACY_TAG="1.10.1"
GIT_URL="https://github.com/provizio/provizio_dds.git"

# Parse args: --force is a flag, everything else is the positional VENV_DIR.
# Keeping these separated matters because callers consume stdout via command
# substitution to pick up the venv path — accepting --force as a positional
# would silently turn the venv path into the string "--force".
force_reinstall=0
venv_dir_arg=""
for arg in "$@"; do
    case "${arg}" in
        --force)
            force_reinstall=1
            ;;
        *)
            if [[ -n "${venv_dir_arg}" ]]; then
                echo "setup_legacy_provizio_dds_venv: unexpected extra argument: ${arg}" >&2
                exit 2
            fi
            venv_dir_arg="${arg}"
            ;;
    esac
done
VENV_DIR="${venv_dir_arg:-${TMPDIR:-/tmp}/provizio_dds_1_10_1_venv}"
MARKER="${VENV_DIR}/.installed.${LEGACY_TAG}"

# Cross-platform venv layout: POSIX puts the interpreter at bin/python3,
# Windows puts it at Scripts/python.exe. Detect via OSTYPE so this script
# also works under Git Bash on the Windows CI runners (which is where we
# need to bootstrap the legacy venv for the cross-version compat test).
case "${OSTYPE:-}" in
    msys*|cygwin*|win32*)
        IS_WINDOWS=1
        VENV_BIN_SUBDIR="Scripts"
        VENV_PYTHON_NAME="python.exe"
        ;;
    *)
        IS_WINDOWS=0
        VENV_BIN_SUBDIR="bin"
        VENV_PYTHON_NAME="python3"
        ;;
esac
VENV_PYTHON="${VENV_DIR}/${VENV_BIN_SUBDIR}/${VENV_PYTHON_NAME}"

# On Git Bash / MSYS, paths printed by this script flow into $GITHUB_ENV and
# then into a native Windows ctest/Python process which does not perform
# MSYS path translation. Emit a native Windows path (`C:\...\python.exe`)
# instead of the MSYS `/c/.../python.exe` form so
# `Path(PROVIZIO_DDS_LEGACY_PYTHON).is_file()` succeeds on the consumer
# side. `cygpath -w` is shipped with Git for Windows.
to_native_path() {
    if [[ "${IS_WINDOWS}" -eq 1 ]] && command -v cygpath >/dev/null 2>&1; then
        cygpath -w "$1"
    else
        printf '%s\n' "$1"
    fi
}

# Stdout must contain only the final venv interpreter path so callers can
# capture it via $(...). Everything else — pip output, build logs, the
# smoke-test prints — goes to stderr.
if [[ -f "${MARKER}" && "${force_reinstall}" -eq 0 ]]; then
    to_native_path "${VENV_PYTHON}"
    exit 0
fi

# Building 1.10.1 from source goes through its bundled CMake + Fast-DDS
# externalproject, which expects the usual system toolchain. Check the
# bare minimum upfront so failures point at the actual missing pieces
# rather than a deep CMake log line. On Windows the python launcher is
# `python` (not `python3`), so probe both forms.
if command -v python3 >/dev/null 2>&1; then
    HOST_PYTHON="python3"
elif command -v python >/dev/null 2>&1; then
    HOST_PYTHON="python"
else
    echo "setup_legacy_provizio_dds_venv: missing required tool: python3 (or python)" >&2
    exit 2
fi
for tool in git cmake; do
    if ! command -v "${tool}" >/dev/null 2>&1; then
        echo "setup_legacy_provizio_dds_venv: missing required tool: ${tool}" >&2
        exit 2
    fi
done
# The C/C++ toolchain is whatever the caller (or CI) has configured.
# POSIX: prefer CC/CXX if exported (clang CI jobs set CC=clang CXX=clang++),
# falling back to the `cc`/`c++` symlinks every Linux distro and macOS
# provide. Don't hard-code gcc/g++ — the system may not have gcc at all.
# Windows: MSVC (`cl`) is the toolchain. The Windows CI step runs after
# `ilammy/msvc-dev-cmd`, which puts `cl` in PATH; probe for it directly
# rather than the POSIX `cc`/`c++` symlinks (which don't exist on a stock
# Windows runner — the script would have failed before pip could even
# invoke the configured MSVC environment).
if [[ "${IS_WINDOWS}" -eq 1 ]]; then
    if ! command -v cl >/dev/null 2>&1; then
        echo "setup_legacy_provizio_dds_venv: missing MSVC toolchain (cl not in PATH); call this script after the msvc-dev-cmd / vcvarsall.bat setup step" >&2
        exit 2
    fi
else
    CC_CANDIDATE="${CC:-cc}"
    CXX_CANDIDATE="${CXX:-c++}"
    if ! command -v "${CC_CANDIDATE}" >/dev/null 2>&1; then
        echo "setup_legacy_provizio_dds_venv: missing C compiler: ${CC_CANDIDATE}" >&2
        exit 2
    fi
    if ! command -v "${CXX_CANDIDATE}" >/dev/null 2>&1; then
        echo "setup_legacy_provizio_dds_venv: missing C++ compiler: ${CXX_CANDIDATE}" >&2
        exit 2
    fi
fi

# Re-create the venv fresh whenever we cross the install-marker boundary so
# stale builds from earlier tag attempts don't shadow the new install.
rm -rf "${VENV_DIR}" >&2
"${HOST_PYTHON}" -m venv "${VENV_DIR}" >&2

# Resolve a Python interpreter the venv can actually use to run pip — on
# minimal containers pip itself sometimes needs an explicit upgrade
# before it can resolve git+https URLs cleanly.
#
# Invoke pip via `python -m pip` rather than the standalone pip executable:
# on Windows pip cannot replace its own running .exe in-place, so
# `pip install --upgrade pip` aborts with
# "ERROR: To modify pip, please run the following command: ... -m pip install"
# The `-m pip` form has python load the package and run pip without holding
# the on-disk launcher, so the upgrade can replace it cleanly. Harmless on
# POSIX too.
"${VENV_PYTHON}" -m pip install --quiet --upgrade pip setuptools wheel >&2

# The 1.10.1 baseline bundles Fast-DDS 2.14.x sources that predate the
# GNU C++ standard library major version 15 header cleanup: libstdc++ no
# longer provides <cstdint> transitively, so the fixed-width integer
# types those sources use (uint8_t and friends) are undeclared on
# toolchains newer than the baseline itself (first hit on ROS2 Lyrical's
# Ubuntu 26.04 containers, with both gcc and clang, as both use
# libstdc++ there). The baseline tag is immutable — the test exists to
# compare against the exact deployed-fleet build — so rather than patch
# it, force-include <cstdint> into every translation unit of its
# Fast-DDS sub-build. The header only declares standard types, so this
# cannot alter the semantics of the built code. The flag reaches the
# failing Fast-DDS sub-build through the environment: pip runs CMake,
# whose ExternalProject step re-invokes CMake as a child process that
# initializes its compile flags from the inherited CXXFLAGS variable.
# Windows is untouched: the MSVC standard library still provides the
# transitive include, and -include is GCC/Clang-specific syntax.
if [[ "${IS_WINDOWS}" -eq 0 ]]; then
    export CXXFLAGS="${CXXFLAGS:+${CXXFLAGS} }-include cstdint"
fi

# SWIG 4.5.0 stopped emitting the Python-2 compatibility aliases its generated
# header used to carry, and the Fast-DDS-python that 1.10.1 pins still calls
# PyInt_FromLong through one of them, so its wrapper fails to compile with
# "use of undeclared identifier 'PyInt_FromLong'". This repository rewrites those
# call sites at fetch time (see CMakeLists.txt), but 1.10.1 is a released tag that
# pip builds exactly as it was, so the macro is supplied from the command line
# instead. PyLong_FromLong is not a guess at what it should be: it is verbatim
# what SWIG's own alias expanded to (python/pyhead.swg).
#
# Injected through CMAKE_PROJECT_INCLUDE rather than as a compile flag, because
# 1.10.1's CMakeLists.txt ERASES a non-empty CMAKE_CXX_FLAGS -- "Runtime analysis
# tools will be disabled due to known issues in Fast-DDS" -- so a -D passed that way
# is silently dropped before any target is created. CMAKE_PROJECT_INCLUDE runs as
# the last step of every project() call, and the directory-scope definition it adds
# survives that wipe and reaches the fetched Fast-DDS-python targets.
#
# Applied ONLY when the installed SWIG actually needs it, because any non-empty
# CMAKE_ARGUMENTS turns 1.10.1's prebuilt binary cache off (its setup.py tests the
# variable verbatim), which would turn a download into a full from-source build of
# Fast-DDS on every Linux job that runs this test.
swig_version=$(swig -version 2>/dev/null | sed -n 's/.*SWIG Version \([0-9][0-9.]*\).*/\1/p' || true)
if [[ -n "${swig_version}" ]] &&
   [[ "$(printf '%s\n%s\n' "4.5.0" "${swig_version}" | sort -V | head -n1)" == "4.5.0" ]]; then
    echo "SWIG ${swig_version} needs the Python-2 alias supplied for the 1.10.1 bindings" >&2
    PY2_ALIAS_CMAKE="${VENV_DIR}/py2_alias.cmake"
    printf '%s\n' 'add_compile_definitions(PyInt_FromLong=PyLong_FromLong)' > "${PY2_ALIAS_CMAKE}"
    export CMAKE_ARGUMENTS="${CMAKE_ARGUMENTS:+${CMAKE_ARGUMENTS} }-DCMAKE_PROJECT_INCLUDE=\"${PY2_ALIAS_CMAKE}\""
fi

# OpenSSL 4 made ASN1_STRING opaque, and the Asio bundled with the baseline's
# Fast-DDS reads its fields, so that Fast-DDS fails to compile against it
# ("member access into incomplete type 'asn1_string_st'"). Homebrew's openssl
# is version 4 now, with openssl@3 still available beside it, so on macOS the
# baseline is built against the latter: the major version it was released with.
# Only the baseline is: this repository's own code builds with either.
#
# Passed through the environment, as CXXFLAGS above is, because 1.10.1 does not
# hand its OPENSSL_ROOT_DIR to its Fast-DDS sub-build, which looks for OpenSSL
# itself; CMake's FindOpenSSL reads the environment variable in both. One set by
# the caller is left alone.
#
# That settles the libraries, but not the headers. CMake passes those of OpenSSL 3
# with -isystem, while Apple's compiler searches /usr/local/include ahead of any
# such directory, and on Intel Macs that is where Homebrew links OpenSSL 4's. Only
# -I comes before it, and only for a directory not also given with -isystem, as
# clang ignores the -I of one that is: hence the directory linking to the headers.
if [[ "${OSTYPE:-}" == darwin* && -z "${OPENSSL_ROOT_DIR:-}" ]] &&
   command -v brew >/dev/null 2>&1; then
    openssl3_prefix="$(brew --prefix openssl@3 2>/dev/null || true)"
    if [[ -n "${openssl3_prefix}" && -f "${openssl3_prefix}/include/openssl/ssl.h" ]]; then
        echo "Building the 1.10.1 baseline against OpenSSL 3 at ${openssl3_prefix}" >&2
        export OPENSSL_ROOT_DIR="${openssl3_prefix}"
        OPENSSL3_HEADERS="${VENV_DIR}/openssl3_headers"
        mkdir -p "${OPENSSL3_HEADERS}"
        ln -s "${openssl3_prefix}/include/openssl" "${OPENSSL3_HEADERS}/openssl"
        export CXXFLAGS="${CXXFLAGS:+${CXXFLAGS} }-I${OPENSSL3_HEADERS}"
    else
        echo "Warning: Homebrew's openssl@3 is not installed, and the 1.10.1 baseline does not" \
             "compile against OpenSSL 4. If it fails to build, run: brew install openssl@3" >&2
    fi
fi

# Build from the immutable tag, not the moving branch — the whole point
# of this test is to compare against the deployed-fleet baseline that
# 1.10.1 represents.
"${VENV_PYTHON}" -m pip install -v "git+${GIT_URL}@${LEGACY_TAG}" >&2

# Smoke-test the install so a subtle compile issue doesn't surface as a
# mystery import failure inside the actual cross-version test runner.
# Run from the venv directory so the implicit `python -c` sys.path[0] (CWD)
# doesn't shadow the venv-bundled provizio_dds_python_types package with the
# in-progress build's same-named module — callers of this script (CI's
# test.sh) chdir to the build tree before invoking us, and the build tree
# contains the SWIG-generated provizio_dds_python_types.py for the *current*
# Fast-DDS version, ABI-incompatible with the 1.10.1 wheel's bundled libs.
(cd "${VENV_DIR}" && "${VENV_PYTHON}" -c "
import provizio_dds
assert hasattr(provizio_dds, 'Publisher')
assert hasattr(provizio_dds, 'Subscriber')
assert hasattr(provizio_dds, 'request')
# The wire-name fingerprint we lock in across versions:
name = provizio_dds.StringPubSubType().getName()
assert name == 'std_msgs::msg::dds_::String_', f'unexpected wire name: {name!r}'
print('legacy provizio_dds smoke test passed:', provizio_dds.__file__)
") >&2

touch "${MARKER}"
to_native_path "${VENV_PYTHON}"
