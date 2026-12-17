# Copyright 2023 Provizio Ltd.
#
# Licensed under the Apache License, Version 2.0 (the "License"); you may not
# use this file except in compliance with the License. You may obtain a copy of
# the License at
#
# http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS, WITHOUT
# WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied. See the
# License for the specific language governing permissions and limitations under
# the License.

cmake_minimum_required(VERSION 3.15.0)

include(ExternalProject)
include(FetchContent)
include("${CMAKE_CURRENT_LIST_DIR}/cmake/fast_dds/imported_targets.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/python_bindings/swig_main_i.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/glob_escape.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/bin_cache/host_abi_compatibility.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/bin_cache/extract.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/bin_cache/missing_file.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/bin_cache/python_required.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/fast_dds/openssl_package.cmake")
include("${CMAKE_CURRENT_LIST_DIR}/cmake/python_bindings/swig_lookup.cmake")

# Configuration
set(PROVIZIO_DDS_IDLS_VERSION "2.1.1" CACHE STRING "provizio_dds_idls version")
set(FAST_DDS_VERSION "v3.6.2.0" CACHE STRING "Fast-DDS git ref (upstream tag, mirrored by the provizio fork)")
set(FAST_DDS_NUMERIC_VERSION "3.6.2.0" CACHE STRING "Fast-DDS numeric version (used for library naming on Windows); must match the upstream CMake project() VERSION at the FAST_DDS_VERSION ref (which may have fewer components than the git tag)")
set(FAST_CDR_VERSION "2.3" CACHE STRING "Fast-CDR major.minor version (for Windows versioned library naming). Must match the Fast-CDR bundled with FAST_DDS_VERSION")
set(LOOK_FOR_FAST_DDS FALSE CACHE BOOL "Try to find Fast-DDS installation, and only build one when not found")
set(FOONATHAN_MEMORY_VENDOR_VERSION "v1.4.1" CACHE STRING "foonathan_memory_vendor git ref (upstream tag, mirrored by the provizio fork)")
set(FAST_DDS_PYTHON_VERSION "v2.6.2.0" CACHE STRING "Fast-DDS-python git ref (upstream tag, mirrored by the provizio fork)")
set(FAST_DDS_PYTHON_NUMERIC_VERSION "2.6.2" CACHE STRING "Fast-DDS-python numeric version (used for CMake project() VERSION); must match the upstream CMake project() VERSION at the FAST_DDS_PYTHON_VERSION ref (which may have fewer components than the git tag)")
set(PROVIZIO_CODING_STANDARDS_VERSION "1.10.6" CACHE STRING "Provizio Coding Standards version")
set(DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS OFF CACHE BOOL "Disable all provizio/coding_standards checks")
set(FORMAT_CMAKE_VERSION "1.7.3" CACHE STRING "Provizio Format.cmake version, without v prefix")
set(ENABLE_TESTS OFF CACHE BOOL "Defines whether tests are built and enabled")
# OFF by default so an ordinary `ctest` run cannot escalate. The three cases it gates
# (network_recovery_carrier, network_recovery_cold_start_hosts, network_recovery_same_host_filter) run their helpers as root
# -- directly when already root, otherwise through `sudo -n` -- to create network
# namespaces. Registering them unconditionally meant a plain `ctest`, or any `-R` regex
# reaching them, did that silently on every host with passwordless sudo; a test the caller
# selects by regex cannot be excluded by name, so the registration itself is the gate.
# See test/network_recovery/CMakeLists.txt.
set(ENABLE_PRIVILEGED_TESTS OFF CACHE BOOL
    "Register the tests that need root / passwordless sudo (they create network namespaces)")
set(PYTHON_BINDINGS OFF CACHE BOOL "Defines whether Python bindings are to be generated")
set(PYTHON_PACKAGES_INSTALL_DIR "" CACHE STRING "Defines an install directory for Python artifacts (or use default if empty)")
set(PYTHON_PIP_PACKAGE OFF CACHE BOOL "Build a pip package, as setup.py does: bundles provizio_dds's own Fast-DDS with everything it loads, and refuses LOOK_FOR_FAST_DDS (needs PYTHON_BINDINGS and PYTHON_PACKAGES_INSTALL_DIR)")
if(PYTHON_PACKAGES_INSTALL_DIR)
    # Normalize to forward slashes. An absolute destination is baked verbatim into
    # the generated cmake_install.cmake, so a native Windows path with backslashes
    # (e.g. "D:\a\...") is re-parsed there as a quoted string and rejected with
    # "Invalid character escape" on sequences like \a, aborting `cmake --install`.
    # Forward slashes are valid path separators on every platform CMake supports.
    string(REPLACE "\\" "/" PYTHON_PACKAGES_INSTALL_DIR "${PYTHON_PACKAGES_INSTALL_DIR}")
endif()
set(IGNORE_BIN_CACHE OFF CACHE BOOL "Enable to force build from sources instead of using prebuilt cache")
set(DONT_INSTALL_STDCPP_LIBS ON CACHE BOOL "When installing from prebuilt binaries, skip standard C++ libraries")
set(INSTALL_ONLY_FULLY_QUALIFIED_FAST_DDS_LIBS OFF CACHE BOOL "Install and link to fully-qualified Fast-DDS libraries to avoid runtime incompatibilities across different .so.major.minor.patch versions, Linux only")
set(DISABLE_EIGEN OFF CACHE BOOL "Force plain-CPU linear algebra in point clouds accumulation for this build even when Eigen3 is installed (consumers make their own choice at compile time -- the accumulation maths path is header-only)")

# Where, under the lib/ of an install (Linux and macOS), the OpenSSL runtime Fast-DDS loads goes: a
# directory of provizio_dds's own, which Fast-DDS's libraries find through an rpath entry of theirs,
# rather than lib/ itself. An install prefix's lib/ is often on every program's library search path
# -- /usr/local/lib is, on most Linux distributions -- and an OpenSSL of ours there would be loaded
# in place of the system's by every program that has no rpath: curl, ssh, python's ssl module, with
# our build's certificates and configuration; installed over the system's own if it lived there too.
# build_cache.sh gives the prebuilt binaries the same rpath entry, so it names this directory as well.
set(PROVIZIO_DDS_PRIVATE_LIB_DIR "provizio_dds")

# What an install(DIRECTORY) of a directory holding that runtime into lib/ is given to leave it out,
# and what installs it into lib/${PROVIZIO_DDS_PRIVATE_LIB_DIR} instead
# (provizio_dds_install_openssl_runtime, see cmake/install_openssl_runtime.cmake).
set(PROVIZIO_DDS_OPENSSL_RUNTIME_EXCLUDES PATTERN "libssl*" EXCLUDE PATTERN "libcrypto*" EXCLUDE)
include("${CMAKE_CURRENT_LIST_DIR}/cmake/install_openssl_runtime.cmake")

# A pip package (PYTHON_PIP_PACKAGE: what setup.py builds, and what the prebuilt Python binaries it
# unpacks are built as) always uses provizio_dds's own Fast-DDS: the one built from source here,
# with the fixes cmake/fast_dds/ patches into it, or the prebuilt binaries made from that. The
# package bundles those libraries next to the bindings, which load them from there, so it runs on
# whatever machine it is installed on. A system Fast-DDS would carry none of the fixes, and none of
# it would be packaged: the wheel would depend on whichever Fast-DDS the machine it lands on happens
# to have. So LOOK_FOR_FAST_DDS is refused for one -- here, ahead of project(), before anything is
# configured or built, and again just after it, which reads a toolchain file that could set it too
# -- and the Fast-DDS built for it takes no foonathan_memory from the system either (see
# PROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY below).
#
# The Python bindings installed as packages (PYTHON_PACKAGES_INSTALL_DIR) are not a pip package by
# themselves: a distribution's recipe that supplies its own Fast-DDS installs them that way against
# it, bundling nothing, and is left to.
macro(provizio_dds_check_pip_package)
    if(PYTHON_PIP_PACKAGE)
        if(NOT PYTHON_BINDINGS OR NOT PYTHON_PACKAGES_INSTALL_DIR)
            message(FATAL_ERROR
                "PYTHON_PIP_PACKAGE needs PYTHON_BINDINGS=ON and a PYTHON_PACKAGES_INSTALL_DIR: a pip "
                "package is the Python bindings installed as packages there.")
        endif()
        if(LOOK_FOR_FAST_DDS)
            # Not remembered. The cache this configure leaves behind would otherwise hold it, and the
            # next configure of the same tree -- the one following the advice below -- would be refused
            # all over again: setup.py configures the one build directory from one install to the next.
            unset(LOOK_FOR_FAST_DDS CACHE)
            message(FATAL_ERROR
                "LOOK_FOR_FAST_DDS cannot be used for a pip package (PYTHON_PIP_PACKAGE, which setup.py "
                "sets): a pip package always bundles provizio_dds's own, patched Fast-DDS. Drop "
                "LOOK_FOR_FAST_DDS (from CMAKE_ARGUMENTS, when installing with pip, or from the toolchain "
                "file) and configure again. To install the Python bindings against a Fast-DDS of the "
                "system's instead, configure without PYTHON_PIP_PACKAGE.")
        endif()
    endif()
endmacro()
# Whether a pip package is asked for, as it is ahead of project(): a toolchain file, which project()
# reads, turning PYTHON_PIP_PACKAGE off would otherwise turn the check after it off as well
set(_PROVIZIO_DDS_PIP_PACKAGE_REQUESTED "${PYTHON_PIP_PACKAGE}")
provizio_dds_check_pip_package()

# Force Release CRT when building Python bindings in Debug mode on Windows.
# Python interpreters (actions/setup-python, system installs) are Release-built
# and use /MD. Debug builds use /MDd, creating a CRT mismatch that causes access
# violations when loading .pyd modules. Force /MD for all targets so the entire
# DLL chain is CRT-compatible with the Release Python interpreter.
set(PROVIZIO_DDS_FORCE_RELEASE_CRT OFF)
# Note: CMAKE_BUILD_TYPE check works because the project uses Ninja (single-config).
# Multi-config generators (Visual Studio) would need generator expressions instead. The build type is
# taken whatever its case, as CMake takes a configuration's name.
string(TOUPPER "${CMAKE_BUILD_TYPE}" _PROVIZIO_DDS_BUILD_TYPE_UPPER)
if(WIN32 AND PYTHON_BINDINGS AND _PROVIZIO_DDS_BUILD_TYPE_UPPER STREQUAL "DEBUG")
    if(POLICY CMP0091)
        cmake_policy(SET CMP0091 NEW)
    endif()
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")
    set(PROVIZIO_DDS_FORCE_RELEASE_CRT ON)
    message(STATUS "Debug+Python on Windows: using Release CRT (/MD) for Python compatibility")
endif()

# Detect the version of provizio_dds from git tag if present, otherwise use yy.mm.dd
find_package(Git REQUIRED)
execute_process(
    COMMAND "${GIT_EXECUTABLE}" tag --points-at HEAD
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
    OUTPUT_VARIABLE VERSION
    ERROR_QUIET OUTPUT_STRIP_TRAILING_WHITESPACE)

if(VERSION STREQUAL "")
    # Tag not found, derive a deterministic version (0.yyyymmdd.hhmmss) from the HEAD commit timestamp
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" show -s --format=%cd --date=format:%Y%m%d
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE COMMIT_DATE
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    execute_process(
        COMMAND "${GIT_EXECUTABLE}" show -s --format=%cd --date=format:%H%M%S
        WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
        OUTPUT_VARIABLE COMMIT_TIME
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    set(PROVIZIO_DDS_VERSION "0.${COMMIT_DATE}.${COMMIT_TIME}")
else(VERSION STREQUAL "")
    string(REGEX MATCH "^[0-9]+\\.[0-9]+\\.[0-9]+" VERSION "${VERSION}")
    set(PROVIZIO_DDS_VERSION "${VERSION}")
endif(VERSION STREQUAL "")

message(STATUS "Version: ${PROVIZIO_DDS_VERSION}")

# Project
project(provizio_dds VERSION ${PROVIZIO_DDS_VERSION})
# Again, now that a toolchain file has been read (see provizio_dds_check_pip_package above), which
# may not turn off a pip package asked for either
if(_PROVIZIO_DDS_PIP_PACKAGE_REQUESTED AND NOT PYTHON_PIP_PACKAGE)
    message(FATAL_ERROR
        "PYTHON_PIP_PACKAGE was asked for (setup.py asks for it), but the toolchain file turns it off. "
        "A pip package is what setup.py builds: leave PYTHON_PIP_PACKAGE to it, and configure again.")
endif()
provizio_dds_check_pip_package()

# Eigen3 (optional): accelerates the point-clouds-accumulation linear algebra (include/provizio/dds/accumulation.h).
# The maths path is HEADER-ONLY: provizio/dds/detail/accumulation_math.h auto-detects Eigen at COMPILE time via
# __has_include, so this find_package only serves provizio_dds's own test builds (include path + the explicit
# PROVIZIO_DDS_DISABLE_EIGEN macro) and the configure-time heads-up below. Consumers decide for themselves by
# making Eigen visible (or not) to their compiler; libprovizio_dds and the bin cache are identical either way.
if(NOT DISABLE_EIGEN)
    find_package(Eigen3 QUIET)
endif(NOT DISABLE_EIGEN)
if(NOT DISABLE_EIGEN AND TARGET Eigen3::Eigen)
    message(STATUS "Eigen3 found: using Eigen for linear algebra operations in point clouds accumulation")
elseif(DISABLE_EIGEN)
    message(STATUS "DISABLE_EIGEN=ON: plain-CPU processing will be used for linear algebra operations in point clouds accumulation")
else()
    message(WARNING "Eigen3 not found: less efficient plain-CPU processing will be used for linear algebra operations in point clouds accumulation")
endif()

# Trying locating bin cache, unless disabled
set(HAS_BIN_CACHE FALSE)

if(NOT IGNORE_BIN_CACHE AND(NOT DEFINED ENV{IGNORE_BIN_CACHE} OR "$ENV{IGNORE_BIN_CACHE}" STREQUAL "FALSE"))
    # These builds drop the cache further down whatever they find (see the three checks below the
    # platform branches), so a missing archive is not why they compile from source and reporting
    # one would only send a reader looking for a cache that would not have been used anyway.
    set(BIN_CACHE_WOULD_BE_DISCARDED FALSE)
    if(ENABLE_TESTS OR STATIC_ANALYSIS OR(PYTHON_BINDINGS AND NOT PYTHON_PACKAGES_INSTALL_DIR))
        set(BIN_CACHE_WOULD_BE_DISCARDED TRUE)
    endif(ENABLE_TESTS OR STATIC_ANALYSIS OR(PYTHON_BINDINGS AND NOT PYTHON_PACKAGES_INSTALL_DIR))

    if(UNIX AND NOT APPLE) # Linux
        # On Linux, 3.8-3.13 share ABI (tag "3"), 3.14+ broke ABI (tag "3_14")
        if(PYTHON_BINDINGS AND PYTHON_PACKAGES_INSTALL_DIR)
            find_package(Python3 COMPONENTS Interpreter QUIET)
            if(Python3_FOUND)
                execute_process(COMMAND ${Python3_EXECUTABLE} -c "import sys; print('3_14' if sys.version_info >= (3, 14) else '3')"
                    OUTPUT_VARIABLE PYTHON_VERSION_TAG OUTPUT_STRIP_TRAILING_WHITESPACE)
            endif(Python3_FOUND)
        endif(PYTHON_BINDINGS AND PYTHON_PACKAGES_INSTALL_DIR)

        execute_process(COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/bin_cache_config_name.sh" "${CMAKE_BUILD_TYPE}" "${PROVIZIO_DDS_IDLS_VERSION}"
            OUTPUT_VARIABLE BIN_CACHE_CONFIG_NAME RESULT_VARIABLE BIN_CACHE_CONFIG_RESULT)
        string(STRIP "${BIN_CACHE_CONFIG_NAME}" BIN_CACHE_CONFIG_NAME)
        set(BIN_CACHE_SOURCE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cache/${BIN_CACHE_CONFIG_NAME}.zip")
        set(BIN_CACHE_PARENT_PATH "${CMAKE_CURRENT_BINARY_DIR}/cache")
        set(BIN_CACHE_PATH "${BIN_CACHE_PARENT_PATH}/${BIN_CACHE_CONFIG_NAME}")
        set(CACHED_PROVIZIO_DDS_SO "${BIN_CACHE_PATH}/lib/libprovizio_dds.so")
        set(CACHED_PROVIZIO_DDS_TYPES_SO "${BIN_CACHE_PATH}/lib/libprovizio_dds_types.so")

        if(PYTHON_VERSION_TAG)
            set(PYTHON_BIN_CACHE_CONFIG_NAME "${BIN_CACHE_CONFIG_NAME}.python${PYTHON_VERSION_TAG}")
            set(PYTHON_BIN_CACHE_SOURCE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip")
            set(PYTHON_BIN_CACHE_PATH "${BIN_CACHE_PARENT_PATH}/${PYTHON_BIN_CACHE_CONFIG_NAME}")
            set(PYTHON_CACHE_PATH "${PYTHON_BIN_CACHE_PATH}/python")
            set(CACHED_PROVIZIO_DDS_PYTHON_TYPES_SO "${PYTHON_CACHE_PATH}/provizio_dds_python_types/_provizio_dds_python_types.so")
        else()
            set(PYTHON_CACHE_PATH "${BIN_CACHE_PATH}/python")
            set(CACHED_PROVIZIO_DDS_PYTHON_TYPES_SO "${PYTHON_CACHE_PATH}/provizio_dds_python_types/_provizio_dds_python_types.so")
        endif(PYTHON_VERSION_TAG)

        # A cache key that names no archive is indistinguishable from a configuration for which no
        # cache was ever published, so say which key was looked for. Three things miss it by design:
        # a build type other than Release, an architecture with no published cache, and any edit to a
        # tracked file (the key covers their contents). Anything else is a bug in how the key is
        # derived - which is exactly how a silently unpopulated architecture went unnoticed before.
        if(NOT BIN_CACHE_WOULD_BE_DISCARDED)
            if(NOT BIN_CACHE_CONFIG_RESULT EQUAL 0)
                # The key script resolves the IDLs revision by asking GitHub, so it exits non-zero
                # with an empty stdout on any configure without egress; on a host it does not
                # support it exits non-zero having printed its refusal to stdout, which would
                # otherwise become the "key" and be reported as an archive missing under that name.
                message(STATUS "Could not work out the prebuilt binaries key (bin_cache_config_name.sh "
                    "exited with ${BIN_CACHE_CONFIG_RESULT}): everything will be built from source.")
            elseif(BIN_CACHE_CONFIG_NAME STREQUAL "")
                # Reported apart from the above, because saying a script that "exited with 0" is why
                # no key could be worked out reads as a contradiction and sends the reader looking
                # at the exit status rather than at the empty output that is the actual symptom.
                message(STATUS "Could not work out the prebuilt binaries key (bin_cache_config_name.sh "
                    "succeeded but named none): everything will be built from source.")
            # Absent only when no earlier configure extracted it here either: the binaries of this key
            # are those of this configuration, and are used from there -- which is how a checkout of
            # the commit before CI's "Bin cache" one, whose key is the same, finds them.
            elseif(NOT EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_SO}")
                message(STATUS "No prebuilt binaries for this configuration (cache/${BIN_CACHE_CONFIG_NAME}.zip "
                    "is absent): everything will be built from source. The cache is published for Release "
                    "builds of unmodified checkouts on the supported architectures only.")
            elseif(PYTHON_VERSION_TAG AND NOT EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
                    AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_SO}")
                message(STATUS "No prebuilt Python binaries for this configuration "
                    "(cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip is absent): everything will be built from source.")
            endif(NOT BIN_CACHE_CONFIG_RESULT EQUAL 0)
        endif(NOT BIN_CACHE_WOULD_BE_DISCARDED)

        # Extract general cache if needed
        set(BIN_CACHE_EXTRACTION_FAILURE "")
        if(EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_SO}")
            provizio_dds_bin_cache_extract("${BIN_CACHE_PATH}" BIN_CACHE_EXTRACTION_FAILURE
                COMMAND unzip -q "${BIN_CACHE_SOURCE_PATH}" -d "<DESTINATION>")
            set(BIN_CACHE_EXTRACTION_ARCHIVE "cache/${BIN_CACHE_CONFIG_NAME}.zip")
        endif(EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_SO}")

        # Extract Python-versioned cache if needed
        if(NOT BIN_CACHE_EXTRACTION_FAILURE AND PYTHON_VERSION_TAG AND EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
                AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_SO}")
            provizio_dds_bin_cache_extract("${PYTHON_BIN_CACHE_PATH}" BIN_CACHE_EXTRACTION_FAILURE
                COMMAND unzip -q "${PYTHON_BIN_CACHE_SOURCE_PATH}" -d "<DESTINATION>")
            set(BIN_CACHE_EXTRACTION_ARCHIVE "cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip")
        endif(NOT BIN_CACHE_EXTRACTION_FAILURE AND PYTHON_VERSION_TAG AND EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
            AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_SO}")

        # What the build hands on of the prebuilt binaries: the two libraries its imported targets name,
        # the Fast-DDS stack they load and the OpenSSL that stack loads, bundled under their versioned names, and with the Python bindings,
        # every Python artifact of a package (cmake/bin_cache/python_required.cmake)
        provizio_dds_bin_cache_missing_file(BIN_CACHE_MISSING_FILE "${BIN_CACHE_PATH}"
            lib/libprovizio_dds.so lib/libprovizio_dds_types.so "lib/libfastdds.so.*" "lib/libfastcdr.so.*"
            "lib/libssl.so.*" "lib/libcrypto.so.*")
        if(NOT BIN_CACHE_MISSING_FILE AND PYTHON_BINDINGS)
            # Every Python artifact the install copies, not the extension module alone: see
            # cmake/bin_cache/python_required.cmake
            provizio_dds_bin_cache_missing_file(BIN_CACHE_MISSING_FILE "${PYTHON_CACHE_PATH}"
                ${PROVIZIO_DDS_BIN_CACHE_PYTHON_REQUIRED_LINUX})
            if(BIN_CACHE_MISSING_FILE)
                set(BIN_CACHE_MISSING_FILE "python/${BIN_CACHE_MISSING_FILE}")
            endif(BIN_CACHE_MISSING_FILE)
        endif(NOT BIN_CACHE_MISSING_FILE AND PYTHON_BINDINGS)

        if(NOT BIN_CACHE_MISSING_FILE)
            # Whether the prebuilt binaries can be used here is decided by the glibc / libstdc++ ABI
            # level they require of the host, which every cache records in its abi_requirements file
            # (see cmake/bin_cache/host_abi_compatibility.cmake for why that, and not the kernel
            # version of the machine that built them, is what matters)
            set(ABI_CHECKED_BIN_CACHE_PATHS "${BIN_CACHE_PATH}")
            if(PYTHON_VERSION_TAG)
                # The Python-versioned zip is only rebuilt together with the general one when the
                # general one is missing, so the two may come from different build machines
                list(APPEND ABI_CHECKED_BIN_CACHE_PATHS "${PYTHON_BIN_CACHE_PATH}")
            endif(PYTHON_VERSION_TAG)

            provizio_dds_bin_cache_host_abi_compatible(BIN_CACHE_ABI_COMPATIBLE BIN_CACHE_ABI_INCOMPATIBILITY_REASON
                ${ABI_CHECKED_BIN_CACHE_PATHS})

            if(BIN_CACHE_ABI_COMPATIBLE)
                set(HAS_BIN_CACHE TRUE)

                if(NOT INSTALL_ONLY_FULLY_QUALIFIED_FAST_DDS_LIBS)
                    # Softlinks need to be added, as cache doesn't include them
                    execute_process(COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/fully_qualified_fastdds_libs.sh" "${BIN_CACHE_PATH}/lib" "revert")
                endif(NOT INSTALL_ONLY_FULLY_QUALIFIED_FAST_DDS_LIBS)

            else(BIN_CACHE_ABI_COMPATIBLE)
                message(STATUS "Prebuilt binaries located, but won't be used as ${BIN_CACHE_ABI_INCOMPATIBILITY_REASON}")
            endif(BIN_CACHE_ABI_COMPATIBLE)
        else(NOT BIN_CACHE_MISSING_FILE)
            # An archive was published under this key but does not hold what the build needs: a
            # truncated or malformed publish, or Python binaries sought in the general archive
            # because no interpreter was found to name their ABI group -- or could not be extracted
            # at all, which is reported as that. The absent-archive cases are reported above and
            # excluded here, so this is the last way a cache could be missed in silence.
            if(NOT BIN_CACHE_WOULD_BE_DISCARDED AND BIN_CACHE_EXTRACTION_FAILURE)
                message(STATUS "The prebuilt binaries published for this configuration could not be extracted "
                    "from ${BIN_CACHE_EXTRACTION_ARCHIVE} (${BIN_CACHE_EXTRACTION_FAILURE}): everything will be "
                    "built from source.")
            elseif(NOT BIN_CACHE_WOULD_BE_DISCARDED AND EXISTS "${BIN_CACHE_SOURCE_PATH}"
                AND(NOT PYTHON_VERSION_TAG OR EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"))
                message(STATUS "The prebuilt binaries published for this configuration do not provide "
                    "${BIN_CACHE_MISSING_FILE}: everything will be built from source.")
            endif(NOT BIN_CACHE_WOULD_BE_DISCARDED AND BIN_CACHE_EXTRACTION_FAILURE)
        endif(NOT BIN_CACHE_MISSING_FILE)
    elseif(WIN32)
        # Find PowerShell
        find_program(POWERSHELL_EXECUTABLE NAMES pwsh powershell)
        if(POWERSHELL_EXECUTABLE)
            execute_process(
                COMMAND "${POWERSHELL_EXECUTABLE}" -ExecutionPolicy Bypass -File "${CMAKE_CURRENT_SOURCE_DIR}/bin_cache_config_name.ps1" "${CMAKE_BUILD_TYPE}" "${PROVIZIO_DDS_IDLS_VERSION}"
                OUTPUT_VARIABLE BIN_CACHE_CONFIG_NAME
                RESULT_VARIABLE BIN_CACHE_CONFIG_RESULT
            )
            string(STRIP "${BIN_CACHE_CONFIG_NAME}" BIN_CACHE_CONFIG_NAME)

            if(BIN_CACHE_CONFIG_RESULT EQUAL 0 AND NOT BIN_CACHE_CONFIG_NAME STREQUAL "")
                set(BIN_CACHE_SOURCE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cache/${BIN_CACHE_CONFIG_NAME}.zip")
                set(BIN_CACHE_PARENT_PATH "${CMAKE_CURRENT_BINARY_DIR}/cache")
                set(BIN_CACHE_PATH "${BIN_CACHE_PARENT_PATH}/${BIN_CACHE_CONFIG_NAME}")
                set(CACHED_PROVIZIO_DDS_DLL "${BIN_CACHE_PATH}/bin/provizio_dds.dll")
                set(CACHED_PROVIZIO_DDS_LIB "${BIN_CACHE_PATH}/lib/provizio_dds.lib")
                set(CACHED_PROVIZIO_DDS_TYPES_DLL "${BIN_CACHE_PATH}/bin/provizio_dds_types.dll")
                set(CACHED_PROVIZIO_DDS_TYPES_LIB "${BIN_CACHE_PATH}/lib/provizio_dds_types.lib")

                # On Windows, .pyd files link against specific pythonXY.dll, so each version needs its own cache
                if(PYTHON_BINDINGS AND PYTHON_PACKAGES_INSTALL_DIR)
                    find_package(Python3 COMPONENTS Interpreter QUIET)
                    if(Python3_FOUND)
                        execute_process(COMMAND ${Python3_EXECUTABLE} -c "import sys; print(f'{sys.version_info.major}{sys.version_info.minor}')"
                            OUTPUT_VARIABLE WIN_PYTHON_VERSION_TAG OUTPUT_STRIP_TRAILING_WHITESPACE)
                    endif(Python3_FOUND)
                endif(PYTHON_BINDINGS AND PYTHON_PACKAGES_INSTALL_DIR)

                if(WIN_PYTHON_VERSION_TAG)
                    set(PYTHON_BIN_CACHE_CONFIG_NAME "${BIN_CACHE_CONFIG_NAME}.python${WIN_PYTHON_VERSION_TAG}")
                    set(PYTHON_BIN_CACHE_SOURCE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip")
                    set(PYTHON_BIN_CACHE_PATH "${BIN_CACHE_PARENT_PATH}/${PYTHON_BIN_CACHE_CONFIG_NAME}")
                    set(PYTHON_CACHE_PATH "${PYTHON_BIN_CACHE_PATH}/python")
                else()
                    set(PYTHON_CACHE_PATH "${BIN_CACHE_PATH}/python")
                endif(WIN_PYTHON_VERSION_TAG)
                set(CACHED_PROVIZIO_DDS_PYTHON_TYPES_PYD "${PYTHON_CACHE_PATH}/provizio_dds_python_types/_provizio_dds_python_types.pyd")

                # Name the key that was looked for - see the Linux branch above for why a miss must
                # not be silent
                if(NOT BIN_CACHE_WOULD_BE_DISCARDED)
                    # Absent only when no earlier configure extracted it either: see the Linux branch
                    if(NOT EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_DLL}")
                        message(STATUS "No prebuilt binaries for this configuration (cache/${BIN_CACHE_CONFIG_NAME}.zip "
                            "is absent): everything will be built from source. The cache is published for Release "
                            "builds of unmodified checkouts only.")
                    elseif(WIN_PYTHON_VERSION_TAG AND NOT EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
                            AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_PYD}")
                        message(STATUS "No prebuilt Python binaries for this configuration "
                            "(cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip is absent): everything will be built from source.")
                    endif(NOT EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_DLL}")
                endif(NOT BIN_CACHE_WOULD_BE_DISCARDED)

                # The paths reach PowerShell through its environment, never inside the command text: a
                # quote in a checkout's path (C:\Users\O'Brien\...) would end a quoted string there early,
                # and PowerShell would run the rest of the path as commands. The archive is named with
                # -LiteralPath, as -Path reads the [ and ] a path may hold as wildcards. Expand-Archive
                # has no such option for the destination, so a build directory whose path holds [ or ]
                # can still fail to extract into: that is reported below, and everything is then built
                # from source.
                # Into the staging directory provizio_dds_bin_cache_extract names in the environment
                set(BIN_CACHE_EXPAND_ARCHIVE "Expand-Archive -LiteralPath $env:PROVIZIO_DDS_BIN_CACHE_ARCHIVE -DestinationPath $env:PROVIZIO_DDS_BIN_CACHE_DESTINATION -Force")

                # Extract general cache if needed
                set(BIN_CACHE_EXTRACTION_FAILURE "")
                if(EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_DLL}")
                    set(ENV{PROVIZIO_DDS_BIN_CACHE_ARCHIVE} "${BIN_CACHE_SOURCE_PATH}")
                    provizio_dds_bin_cache_extract("${BIN_CACHE_PATH}" BIN_CACHE_EXTRACTION_FAILURE
                        COMMAND "${POWERSHELL_EXECUTABLE}" -Command "${BIN_CACHE_EXPAND_ARCHIVE}")
                    set(BIN_CACHE_EXTRACTION_ARCHIVE "cache/${BIN_CACHE_CONFIG_NAME}.zip")
                endif(EXISTS "${BIN_CACHE_SOURCE_PATH}" AND NOT EXISTS "${CACHED_PROVIZIO_DDS_DLL}")

                # Extract Python-versioned cache if needed
                if(NOT BIN_CACHE_EXTRACTION_FAILURE AND WIN_PYTHON_VERSION_TAG AND EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
                        AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_PYD}")
                    set(ENV{PROVIZIO_DDS_BIN_CACHE_ARCHIVE} "${PYTHON_BIN_CACHE_SOURCE_PATH}")
                    provizio_dds_bin_cache_extract("${PYTHON_BIN_CACHE_PATH}" BIN_CACHE_EXTRACTION_FAILURE
                        COMMAND "${POWERSHELL_EXECUTABLE}" -Command "${BIN_CACHE_EXPAND_ARCHIVE}")
                    set(BIN_CACHE_EXTRACTION_ARCHIVE "cache/${PYTHON_BIN_CACHE_CONFIG_NAME}.zip")
                endif(NOT BIN_CACHE_EXTRACTION_FAILURE AND WIN_PYTHON_VERSION_TAG AND EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"
                    AND NOT EXISTS "${CACHED_PROVIZIO_DDS_PYTHON_TYPES_PYD}")
                unset(ENV{PROVIZIO_DDS_BIN_CACHE_ARCHIVE})

                # What the build hands on - see the Linux branch above: here the two libraries with the
                # import libraries a consumer links, and Fast-DDS's likewise
                provizio_dds_bin_cache_missing_file(BIN_CACHE_MISSING_FILE "${BIN_CACHE_PATH}"
                    bin/provizio_dds.dll lib/provizio_dds.lib bin/provizio_dds_types.dll lib/provizio_dds_types.lib
                    "bin/fastdds*.dll" "lib/fastdds*.lib" "bin/fastcdr*.dll" "lib/fastcdr*.lib"
                    "bin/libssl-3*.dll" "bin/libcrypto-3*.dll")
                if(NOT BIN_CACHE_MISSING_FILE AND PYTHON_BINDINGS)
                    # See the Linux branch above
                    provizio_dds_bin_cache_missing_file(BIN_CACHE_MISSING_FILE "${PYTHON_CACHE_PATH}"
                        ${PROVIZIO_DDS_BIN_CACHE_PYTHON_REQUIRED_WINDOWS})
                    if(BIN_CACHE_MISSING_FILE)
                        set(BIN_CACHE_MISSING_FILE "python/${BIN_CACHE_MISSING_FILE}")
                    endif(BIN_CACHE_MISSING_FILE)
                endif(NOT BIN_CACHE_MISSING_FILE AND PYTHON_BINDINGS)

                if(NOT BIN_CACHE_MISSING_FILE)
                    set(HAS_BIN_CACHE TRUE)
                else(NOT BIN_CACHE_MISSING_FILE)
                    # See the Linux branch above: an archive published for this key that does not
                    # hold what the build needs, or could not be extracted, is the last silent miss left.
                    if(NOT BIN_CACHE_WOULD_BE_DISCARDED AND BIN_CACHE_EXTRACTION_FAILURE)
                        message(STATUS "The prebuilt binaries published for this configuration could not be extracted "
                            "from ${BIN_CACHE_EXTRACTION_ARCHIVE} (${BIN_CACHE_EXTRACTION_FAILURE}): everything will be "
                            "built from source.")
                    elseif(NOT BIN_CACHE_WOULD_BE_DISCARDED AND EXISTS "${BIN_CACHE_SOURCE_PATH}"
                        AND(NOT WIN_PYTHON_VERSION_TAG OR EXISTS "${PYTHON_BIN_CACHE_SOURCE_PATH}"))
                        message(STATUS "The prebuilt binaries published for this configuration do not provide "
                            "${BIN_CACHE_MISSING_FILE}: everything will be built from source.")
                    endif(NOT BIN_CACHE_WOULD_BE_DISCARDED AND BIN_CACHE_EXTRACTION_FAILURE)
                endif(NOT BIN_CACHE_MISSING_FILE)
            else(BIN_CACHE_CONFIG_RESULT EQUAL 0 AND NOT BIN_CACHE_CONFIG_NAME STREQUAL "")
                # Gated like every other cache message, and split by cause for the same reasons as
                # the Linux branch above: a build that would have dropped the cache anyway must not
                # report a miss, and a script that "exited with 0" must not be given as the reason
                # no key could be worked out.
                if(NOT BIN_CACHE_WOULD_BE_DISCARDED)
                    if(NOT BIN_CACHE_CONFIG_RESULT EQUAL 0)
                        message(STATUS "Could not work out the prebuilt binaries key (bin_cache_config_name.ps1 "
                            "exited with ${BIN_CACHE_CONFIG_RESULT}): everything will be built from source.")
                    else(NOT BIN_CACHE_CONFIG_RESULT EQUAL 0)
                        message(STATUS "Could not work out the prebuilt binaries key (bin_cache_config_name.ps1 "
                            "succeeded but named none): everything will be built from source.")
                    endif(NOT BIN_CACHE_CONFIG_RESULT EQUAL 0)
                endif(NOT BIN_CACHE_WOULD_BE_DISCARDED)
            endif(BIN_CACHE_CONFIG_RESULT EQUAL 0 AND NOT BIN_CACHE_CONFIG_NAME STREQUAL "")
        else(POWERSHELL_EXECUTABLE)
            if(NOT BIN_CACHE_WOULD_BE_DISCARDED)
                message(STATUS "PowerShell not found, so the prebuilt binaries key cannot be worked out: "
                    "everything will be built from source.")
            endif(NOT BIN_CACHE_WOULD_BE_DISCARDED)
        endif(POWERSHELL_EXECUTABLE)
    endif(UNIX AND NOT APPLE)
endif(NOT IGNORE_BIN_CACHE AND(NOT DEFINED ENV{IGNORE_BIN_CACHE} OR "$ENV{IGNORE_BIN_CACHE}" STREQUAL "FALSE"))

# No static analysis in macOS+clang due to https://bugs.llvm.org/show_bug.cgi?id=47460
if(STATIC_ANALYSIS AND APPLE AND CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    message(WARNING "macOS clang-tidy is broken when compiling with clang. Disabling STATIC_ANALYSIS.")
    set(STATIC_ANALYSIS
        "OFF"
        CACHE STRING "Static analysis" FORCE)
endif(STATIC_ANALYSIS AND APPLE AND CMAKE_CXX_COMPILER_ID MATCHES "Clang")

if(STATIC_ANALYSIS AND HAS_BIN_CACHE)
    message(STATUS "Prebuilt binaries located, but won't be used as STATIC_ANALYSIS is enabled")
    set(HAS_BIN_CACHE FALSE)
endif(STATIC_ANALYSIS AND HAS_BIN_CACHE)

if(ENABLE_TESTS AND HAS_BIN_CACHE)
    message(STATUS "Prebuilt binaries located, but won't be used as tests are enabled")
    set(HAS_BIN_CACHE FALSE)
endif(ENABLE_TESTS AND HAS_BIN_CACHE)

if(PYTHON_BINDINGS AND NOT PYTHON_PACKAGES_INSTALL_DIR AND HAS_BIN_CACHE)
    message(STATUS "Prebuilt binaries located, but won't be used as PYTHON_PACKAGES_INSTALL_DIR is not specified")
    set(HAS_BIN_CACHE FALSE)
endif(PYTHON_BINDINGS AND NOT PYTHON_PACKAGES_INSTALL_DIR AND HAS_BIN_CACHE)

# Provizio Config Standards - Enables multiple quality checks (see https://github.com/provizio/coding_standards)
if(NOT DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS)
    set(_provizio_standards_url
        "https://raw.githubusercontent.com/provizio/coding_standards/${PROVIZIO_CODING_STANDARDS_VERSION}/cpp/cmake/StandardConfig.cmake")
    set(_provizio_standards_file "${CMAKE_BINARY_DIR}/StandardConfig.cmake")
    # Retry — Docker / CI runners hit raw.githubusercontent.com transient
    # failures (TLS handshake reset, DNS hiccup, GitHub Raw 5xx) often enough
    # that a single attempt is flaky. Without an explicit STATUS check, a
    # silent download failure surfaces as "Unknown CMake command StandardConfig"
    # on the include() + StandardConfig() lines below, which is misleading.
    set(_provizio_standards_attempts 3)
    set(_provizio_standards_downloaded FALSE)
    foreach(_attempt RANGE 1 ${_provizio_standards_attempts})
        file(REMOVE "${_provizio_standards_file}")
        file(DOWNLOAD
            "${_provizio_standards_url}"
            "${_provizio_standards_file}"
            TLS_VERIFY ON
            TIMEOUT 60
            STATUS _provizio_standards_status
            LOG _provizio_standards_log)
        list(GET _provizio_standards_status 0 _provizio_standards_code)
        list(GET _provizio_standards_status 1 _provizio_standards_msg)
        if(_provizio_standards_code EQUAL 0)
            # CMake reports success even on a 0-byte body, so verify the file
            # actually has content before calling include() on it.
            file(SIZE "${_provizio_standards_file}" _provizio_standards_size)
            if(_provizio_standards_size GREATER 0)
                set(_provizio_standards_downloaded TRUE)
                break()
            endif()
            set(_provizio_standards_msg "downloaded file is empty (0 bytes)")
        endif()
        message(STATUS
            "Provizio coding_standards download attempt ${_attempt}/${_provizio_standards_attempts} "
            "failed: ${_provizio_standards_msg} (status ${_provizio_standards_code})")
    endforeach()
    if(NOT _provizio_standards_downloaded)
        message(FATAL_ERROR
            "Failed to download Provizio coding_standards after ${_provizio_standards_attempts} attempts.\n"
            "  URL:    ${_provizio_standards_url}\n"
            "  Status: ${_provizio_standards_msg} (code ${_provizio_standards_code})\n"
            "Likely causes: transient network / DNS / TLS issue on this runner, "
            "GitHub Raw outage, or an invalid PROVIZIO_CODING_STANDARDS_VERSION "
            "(\"${PROVIZIO_CODING_STANDARDS_VERSION}\").\n"
            "Last download log:\n${_provizio_standards_log}")
    endif()
    include("${_provizio_standards_file}")
    StandardConfig(SAFETY_CRITICAL)
else(NOT DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS)
    set(CMAKE_CXX_STANDARD 17)
    if(MSVC)
        # Applied globally because Fast-DDS headers trigger these in all consuming targets:
        # /wd4068: unknown pragma (Fast-DDS uses GCC pragmas)
        # /wd4996: deprecated API (Fast-DDS uses deprecated POSIX functions)
        add_compile_options("$<$<COMPILE_LANGUAGE:CXX>:/EHsc>" /wd4068 /wd4996)
    endif(MSVC)
    if(STATIC_ANALYSIS)
        message(WARNING "STATIC_ANALYSIS setting doesn't have any effect when DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS is ON")
    endif(STATIC_ANALYSIS)
    # The runtime sanitizers are wired through coding_standards' StandardConfig (it sets the -fsanitize
    # flags). With the standards checks disabled StandardConfig never runs, so ENABLE_ASAN / ENABLE_TSAN
    # / ENABLE_MSAN silently produce an UNinstrumented build — warn rather than mislead.
    if(ENABLE_ASAN OR ENABLE_TSAN OR ENABLE_MSAN)
        message(WARNING "ENABLE_ASAN/ENABLE_TSAN/ENABLE_MSAN have no effect when DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS is ON: "
            "the sanitizer flags come from coding_standards, which is not loaded. The build will NOT be instrumented.")
    endif(ENABLE_ASAN OR ENABLE_TSAN OR ENABLE_MSAN)
endif(NOT DISABLE_PROVIZIO_CODING_STANDARDS_CHECKS)

if(WIN32)
    # NOMINMAX: prevents <windows.h> from macro-defining `min` / `max`,
    # which clobber std::numeric_limits<...>::min() / ::max() in Fast-DDS
    # headers (e.g. ThreadSettings.hpp).
    # WIN32_LEAN_AND_MEAN: skip rarely used pieces of <windows.h>.
    # _WIN32_WINNT=0x0600 / NTDDI_VERSION=NTDDI_VISTA: required by
    # netioapi.h for NotifyUnicastIpAddressChange / CancelMibChangeNotify2
    # used by the network-auto-recovery Windows monitor.
    # Applied globally as compiler -D flags so the values are seen before
    # ANY include — and so downstream consumers transitively pulling
    # Fast-DDS via provizio_dds headers also get the same surface. Set
    # OUTSIDE the coding-standards if/else above so it activates on every
    # Windows build, including the StandardConfig(SAFETY_CRITICAL) branch
    # that downstream consumers take.
    add_compile_definitions(
        NOMINMAX
        WIN32_LEAN_AND_MEAN
        _WIN32_WINNT=0x0600
        NTDDI_VERSION=0x06000000
    )
endif(WIN32)

# Runtime sanitizers are driven by provizio/coding_standards (StandardConfig.cmake): ENABLE_ASAN
# (defaulted on in Debug), ENABLE_TSAN or ENABLE_MSAN, which append the matching -fsanitize flags to
# CMAKE_CXX_FLAGS / CMAKE_C_FLAGS. They were historically force-disabled here due to issues in older
# Fast-DDS; those are now handled at runtime via suppression files (see test/sanitizers/, applied
# through ASAN_OPTIONS / UBSAN_OPTIONS / TSAN_OPTIONS) rather than by disabling, so on GCC/Clang the
# flags are honored.
set(PROVIZIO_DDS_SANITIZER_FLAGS "")
string(REGEX MATCHALL "-fsanitize=[A-Za-z,]+" _provizio_dds_san_tokens "${CMAKE_CXX_FLAGS}")
if(MSVC)
    # coding_standards emits GCC/Clang `-fsanitize=` syntax unconditionally, which MSVC's cl.exe
    # rejects; strip it on Windows (sanitizer builds here target Linux/macOS only). Mirrors the
    # original force-disable that kept Windows Debug builds working.
    set(ENABLE_ASAN FALSE)
    set(ENABLE_TSAN FALSE)
    set(ENABLE_MSAN FALSE)
    string(REGEX REPLACE " *-fsanitize=[A-Za-z,]+" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
    string(REGEX REPLACE " *-fsanitize=[A-Za-z,]+" "" CMAKE_C_FLAGS "${CMAKE_C_FLAGS}")
elseif(PYTHON_BINDINGS AND _provizio_dds_san_tokens)
    # The instrumented provizio_dds / Fast-DDS / Fast-CDR shared libraries are dlopen'd by an
    # UNINSTRUMENTED Python interpreter, which cannot resolve the sanitizer runtime symbols
    # (e.g. __ubsan_vptr_type_cache, __asan_*) and fails at import. Build the Python-binding
    # configuration uninstrumented; the C++ sanitizer coverage comes from the PYTHON_BINDINGS=OFF Debug
    # jobs that build the identical library from source.
    message(STATUS "PYTHON_BINDINGS is ON: disabling runtime sanitizers (an uninstrumented Python interpreter cannot load instrumented modules)")
    set(ENABLE_ASAN FALSE)
    set(ENABLE_TSAN FALSE)
    set(ENABLE_MSAN FALSE)
    string(REGEX REPLACE " *-fsanitize=[A-Za-z,]+" "" CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS}")
    string(REGEX REPLACE " *-fsanitize=[A-Za-z,]+" "" CMAKE_C_FLAGS "${CMAKE_C_FLAGS}")
elseif(_provizio_dds_san_tokens)
    # GCC/Clang (Linux/macOS), no Python bindings: honor the active sanitizer and capture just its
    # -fsanitize flags so the Fast-DDS and foonathan_memory sub-builds — separate ExternalProjects that
    # do NOT inherit CMAKE_CXX_FLAGS — are instrumented too; a half-instrumented stack misses real
    # races AND reports false ones.
    string(REPLACE ";" " " PROVIZIO_DDS_SANITIZER_FLAGS "${_provizio_dds_san_tokens}")
    message(STATUS "Runtime sanitizer active (coding_standards): ${PROVIZIO_DDS_SANITIZER_FLAGS}; instrumenting foonathan_memory and Fast-DDS to match")
endif()

if(HAS_BIN_CACHE)
    message(STATUS "Prebuilt binaries are located and will be used...")

    add_library(provizio_dds SHARED IMPORTED)
    add_library(provizio_dds_types SHARED IMPORTED)

    if(WIN32)
        set_target_properties(provizio_dds PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${BIN_CACHE_PATH}/include"
            IMPORTED_CONFIGURATIONS "RELEASE;DEBUG"
            IMPORTED_IMPLIB "${CACHED_PROVIZIO_DDS_LIB}"
            IMPORTED_LOCATION "${CACHED_PROVIZIO_DDS_DLL}"
            MAP_IMPORTED_CONFIG_RELWITHDEBINFO ${CMAKE_BUILD_TYPE}
            MAP_IMPORTED_CONFIG_MINSIZEREL ${CMAKE_BUILD_TYPE}
        )
        set_target_properties(provizio_dds_types PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${BIN_CACHE_PATH}/include"
            IMPORTED_CONFIGURATIONS "RELEASE;DEBUG"
            IMPORTED_IMPLIB "${CACHED_PROVIZIO_DDS_TYPES_LIB}"
            IMPORTED_LOCATION "${CACHED_PROVIZIO_DDS_TYPES_DLL}"
            MAP_IMPORTED_CONFIG_RELWITHDEBINFO ${CMAKE_BUILD_TYPE}
            MAP_IMPORTED_CONFIG_MINSIZEREL ${CMAKE_BUILD_TYPE}
        )
    else(WIN32)
        set_target_properties(provizio_dds PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${BIN_CACHE_PATH}/include"
            IMPORTED_CONFIGURATIONS "RELEASE;DEBUG"
            IMPORTED_LOCATION "${CACHED_PROVIZIO_DDS_SO}"
            MAP_IMPORTED_CONFIG_RELWITHDEBINFO ${CMAKE_BUILD_TYPE}
            MAP_IMPORTED_CONFIG_MINSIZEREL ${CMAKE_BUILD_TYPE}
        )
        set_target_properties(provizio_dds_types PROPERTIES
            INTERFACE_INCLUDE_DIRECTORIES "${BIN_CACHE_PATH}/include"
            IMPORTED_CONFIGURATIONS "RELEASE;DEBUG"
            IMPORTED_LOCATION "${CACHED_PROVIZIO_DDS_TYPES_SO}"
            MAP_IMPORTED_CONFIG_RELWITHDEBINFO ${CMAKE_BUILD_TYPE}
            MAP_IMPORTED_CONFIG_MINSIZEREL ${CMAKE_BUILD_TYPE}
        )
    endif(WIN32)

    install(DIRECTORY "${BIN_CACHE_PATH}/include/" DESTINATION include)

    if(WIN32)
        install(DIRECTORY "${BIN_CACHE_PATH}/lib/" DESTINATION lib
            PATTERN "cmake" EXCLUDE)
        install(DIRECTORY "${BIN_CACHE_PATH}/bin/" DESTINATION bin)
    else()
        # The prebuilt binaries carry the OpenSSL their Fast-DDS was built against, next to it, and
        # it goes where an install keeps that apart (see PROVIZIO_DDS_PRIVATE_LIB_DIR)
        if(DONT_INSTALL_STDCPP_LIBS)
            install(DIRECTORY "${BIN_CACHE_PATH}/lib/" DESTINATION lib
                PATTERN "libstdc++.so*" EXCLUDE
                PATTERN "libgcc_s.so*" EXCLUDE
                PATTERN "cmake" EXCLUDE
                ${PROVIZIO_DDS_OPENSSL_RUNTIME_EXCLUDES}
            )
        else()
            install(DIRECTORY "${BIN_CACHE_PATH}/lib/" DESTINATION lib
                PATTERN "cmake" EXCLUDE
                ${PROVIZIO_DDS_OPENSSL_RUNTIME_EXCLUDES})
        endif()
        provizio_dds_install_openssl_runtime("${BIN_CACHE_PATH}/lib")
    endif()

    if(PYTHON_BINDINGS)
        # Output the version to the version file, to be used by setup.py
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/version.txt" "${PROVIZIO_DDS_VERSION}")

        if(NOT PYTHON_PACKAGES_INSTALL_DIR)
            message(FATAL_ERROR "Using prebuilt Python binaries requires PYTHON_PACKAGES_INSTALL_DIR to be specified")
        endif(NOT PYTHON_PACKAGES_INSTALL_DIR)

        provizio_dds_glob_escape(_PYTHON_CACHE_PATTERN "${PYTHON_CACHE_PATH}")
        file(GLOB PYTHON_DIRS "${_PYTHON_CACHE_PATTERN}/*")

        foreach(entry ${PYTHON_DIRS})
            if(IS_DIRECTORY ${entry})
                install(DIRECTORY "${entry}" DESTINATION "${PYTHON_PACKAGES_INSTALL_DIR}")
            else(IS_DIRECTORY ${entry})
                install(FILES "${entry}" DESTINATION "${PYTHON_PACKAGES_INSTALL_DIR}")
            endif(IS_DIRECTORY ${entry})
        endforeach(entry ${PYTHON_DIRS})
    endif(PYTHON_BINDINGS)
else(HAS_BIN_CACHE)
    # Where the tree being installed goes, for the install steps of our own below that write or
    # remove files by path: under the prefix of the install being run and the DESTDIR of a staged
    # one, as file(INSTALL) places everything else (see cmake/install_root.cmake).
    install(CODE "include([==[${PROJECT_SOURCE_DIR}/cmake/install_root.cmake]==])
        provizio_dds_install_root(_provizio_dds_install_root)")

    # RPATH to look for libraries in expected locations
    if(NOT WIN32)
        # RPATH to look for shared libraries in expected locations
        if(APPLE)
            set(RPATH_ORIGIN "@loader_path")
            set(RPATH_DIV ";")
        elseif(UNIX)
            set(RPATH_ORIGIN "$ORIGIN")
            set(RPATH_DIV ":")
        endif(APPLE)

        # The separator goes in only ahead of a value that already has something in it. An
        # EMPTY rpath element is the CURRENT WORKING DIRECTORY to the dynamic loader (glibc's
        # fillin_rpath substitutes "./" for it), so a leading separator here -- which is what
        # appending to an unset CMAKE_INSTALL_RPATH used to produce -- puts every consumer's
        # working directory on the search path of every library we ship, ahead of $ORIGIN.
        # Anything that drops a libfastdds.so.3.6, libfastcdr.so.2 or libstdc++.so.6 into the
        # directory a Provizio process is started from would then be loaded in preference to
        # the real one.
        # STREQUAL rather than if(CMAKE_INSTALL_RPATH), which is a BOOLEAN test: a caller
        # passing -DCMAKE_INSTALL_RPATH=OFF (or 0, or NOTFOUND) meaning "no rpath please" would
        # take the false branch and have their value concatenated straight onto the next one,
        # yielding a first element of "OFF$ORIGIN" -- a RELATIVE path, which the loader resolves
        # against the working directory, reinstating the very thing this guard removes. A value
        # the caller ended with a separator of their own is trimmed for the same reason.
        string(REGEX REPLACE "${RPATH_DIV}+$" "" CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_RPATH}")
        if(NOT CMAKE_INSTALL_RPATH STREQUAL "")
            set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_RPATH}${RPATH_DIV}")
        endif()

        # $ORIGIN for a library beside its dependencies, $ORIGIN/../lib for an executable in
        # a sibling bin/. Between them they cover the installed layout wherever it is moved
        # to, which is why CMAKE_INSTALL_PREFIX/lib is deliberately NOT added: it is the
        # BUILD machine's absolute path, baked into a shipped binary, where it is at best
        # redundant with the two relative entries and at worst a directory that exists only
        # on the machine that produced the binaries (the prebuilt caches carried their CI
        # runner's checkout path all the way to customers).
        set(CMAKE_INSTALL_RPATH "${CMAKE_INSTALL_RPATH}${RPATH_ORIGIN}${RPATH_DIV}${RPATH_ORIGIN}/../lib")
    endif(NOT WIN32)

    # Help it find OpenSSL in macOS
    if(APPLE AND NOT OPENSSL_ROOT_DIR)
        find_package(openssl QUIET)

        if(NOT openssl_FOUND)
            set(OPENSSL_ROOT_DIR "/usr/local/opt/openssl") # As in the brew package
            find_package(openssl REQUIRED)
        endif(NOT openssl_FOUND)
    endif(APPLE AND NOT OPENSSL_ROOT_DIR)

    # clang-tidy requires at least one enabled check to succeed, hence using an exotic check type to disable actual checks in auto-generated code
    set(CLANG_TIDY_DISABLE "Checks: 'cppcoreguidelines-avoid-reference-coroutine-parameters'\n")

    # Check if Fast-DDS installation is present in the system
    if(LOOK_FOR_FAST_DDS)
        if(NOT fastcdr_FOUND)
            find_package(fastcdr QUIET)
        endif()

        if(NOT fastdds_FOUND)
            find_package(fastdds QUIET)
        endif()
    endif(LOOK_FOR_FAST_DDS)

    if(LOOK_FOR_FAST_DDS AND fastcdr_FOUND AND fastdds_FOUND)
        message(STATUS "Fast-DDS version ${fastdds_VERSION} found at ${fastdds_DIR} and will be used.")
        set(FAST_DDS_DEPENDENCIES)
        set(FAST_DDS_INCLUDE_DIRS)
        set(FASTDDS_LIB "fastdds")
        set(FASTCDR_LIB "fastcdr")
    else(LOOK_FOR_FAST_DDS AND fastcdr_FOUND AND fastdds_FOUND)
        # Let's build Fast-DDS
        message(STATUS "Fast-DDS will be built. Version ${FAST_DDS_VERSION} with foonathan_memory_vendor version ${FOONATHAN_MEMORY_VENDOR_VERSION}.")

        # When forcing Release CRT for Python compatibility, build Fast-DDS in
        # Release to ensure the entire DLL chain uses /MD consistently.
        set(_FAST_DDS_BUILD_TYPE "${CMAKE_BUILD_TYPE}")
        if(PROVIZIO_DDS_FORCE_RELEASE_CRT)
            set(_FAST_DDS_BUILD_TYPE "Release")
        endif()

        # OpenSSL is used by Fast-DDS for its TLS transport, and its security plugin when SECURITY is on
        find_package(OpenSSL REQUIRED)
        # How Fast-DDS is to find this same OpenSSL (see FAST_DDS_CMAKE_ARGS). Empty for a package
        # whose configuration names no include directory plainly, which only the package branch below
        # can get: FindOpenSSL always sets one
        provizio_dds_openssl_include_dir(_OPENSSL_INCLUDE_DIR)
        get_filename_component(_OPENSSL_ROOT "${_OPENSSL_INCLUDE_DIR}" DIRECTORY)
        set(PROVIZIO_DDS_OPENSSL_ARGS)
        if(DEFINED OPENSSL_USE_STATIC_LIBS)
            # A choice made for this lookup holds for Fast-DDS's as well, whichever way it is made
            list(APPEND PROVIZIO_DDS_OPENSSL_ARGS "-DOPENSSL_USE_STATIC_LIBS=${OPENSSL_USE_STATIC_LIBS}")
        endif()
        if(OpenSSL_CONFIG)
            # Found as a package (Conan's, say), whose configuration names the libraries' dependencies
            # as packages of their own — a static OpenSSL's zlib — which FindOpenSSL knows nothing
            # of. Fast-DDS is given a FindOpenSSL loading that same configuration, in the configuration
            # (build type) provizio_dds consumes it in.
            string(TOUPPER "${CMAKE_BUILD_TYPE}" _OPENSSL_BUILD_TYPE_UPPER)
            if(PROVIZIO_DDS_FORCE_RELEASE_CRT)
                # Fast-DDS builds as Release then, for the release CRT, which a Debug package's OpenSSL
                # does not use: it takes the package's Release configuration. Where the package has none,
                # Conan's, whose targets hold each configuration's settings as generator expressions,
                # fails to build rather than mix the two CRTs, while a package naming its configurations
                # plainly falls back to the one it has.
                set(PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG)
            elseif(CMAKE_MAP_IMPORTED_CONFIG_${_OPENSSL_BUILD_TYPE_UPPER})
                set(PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG "${CMAKE_MAP_IMPORTED_CONFIG_${_OPENSSL_BUILD_TYPE_UPPER}}")
            else()
                set(PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG "${CMAKE_BUILD_TYPE}")
            endif()
            set(PROVIZIO_DDS_OPENSSL_MODULE_DIR "${CMAKE_CURRENT_BINARY_DIR}/fast_dds_openssl")
            provizio_dds_write_openssl_find_module("${PROVIZIO_DDS_OPENSSL_MODULE_DIR}" "${PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG}")
        else()
            # Found by CMake's FindOpenSSL, which Fast-DDS runs too. Given a root, it searches that
            # alone; given the files it found — the cache entries it keeps them in — it takes exactly
            # those, where a search of the root would miss a multiarch directory such as
            # /usr/lib/x86_64-linux-gnu, and with MSVC choose among the variants a root holds.
            list(APPEND PROVIZIO_DDS_OPENSSL_ARGS "-DOPENSSL_ROOT_DIR=${_OPENSSL_ROOT}"
                "-DOPENSSL_INCLUDE_DIR=${_OPENSSL_INCLUDE_DIR}")
            if(MSVC)
                foreach(_OPENSSL_VAR IN ITEMS LIB_EAY_RELEASE LIB_EAY_DEBUG SSL_EAY_RELEASE SSL_EAY_DEBUG)
                    if(${_OPENSSL_VAR})
                        list(APPEND PROVIZIO_DDS_OPENSSL_ARGS "-D${_OPENSSL_VAR}=${${_OPENSSL_VAR}}")
                    endif()
                endforeach()
            elseif(EXISTS "${OPENSSL_CRYPTO_LIBRARY}" AND EXISTS "${OPENSSL_SSL_LIBRARY}")
                list(APPEND PROVIZIO_DDS_OPENSSL_ARGS "-DOPENSSL_CRYPTO_LIBRARY=${OPENSSL_CRYPTO_LIBRARY}"
                    "-DOPENSSL_SSL_LIBRARY=${OPENSSL_SSL_LIBRARY}")
                get_filename_component(_OPENSSL_CRYPTO_EXT "${OPENSSL_CRYPTO_LIBRARY}" LAST_EXT)
                # MinGW's import library of a DLL, libcrypto.dll.a, ends like a static one
                if(NOT DEFINED OPENSSL_USE_STATIC_LIBS AND _OPENSSL_CRYPTO_EXT STREQUAL CMAKE_STATIC_LIBRARY_SUFFIX
                        AND NOT OPENSSL_CRYPTO_LIBRARY MATCHES "\\.dll\\.a$")
                    # A static library's own dependencies (threads, dl) FindOpenSSL adds only when told
                    list(APPEND PROVIZIO_DDS_OPENSSL_ARGS "-DOPENSSL_USE_STATIC_LIBS=ON")
                endif()
            endif()
        endif()
        # Where that OpenSSL's shared libraries can be, for those Fast-DDS loads to be placed next to
        # it (see the openssl_runtime step of libfast_dds), those of the configuration Fast-DDS links
        # first: of its build type, or what a target, or the FindOpenSSL given to Fast-DDS, maps that
        # onto
        set(_OPENSSL_MAPPED_CONFIG "")
        if(PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG)
            list(GET PROVIZIO_DDS_OPENSSL_PACKAGE_CONFIG 0 _OPENSSL_MAPPED_CONFIG)
        endif()
        provizio_dds_openssl_runtime_dirs(PROVIZIO_DDS_OPENSSL_RUNTIME_DIRS "${_FAST_DDS_BUILD_TYPE}"
            "${_OPENSSL_MAPPED_CONFIG}")

        # foonathan_memory_vendor (Required for Fast-DDS)
        set(FOONATHAN_MEMORY_DIR "${CMAKE_CURRENT_BINARY_DIR}/foonathan_memory")
        file(MAKE_DIRECTORY "${FOONATHAN_MEMORY_DIR}")
        # When forcing Release CRT for Python compatibility, build foonathan_memory
        # in Release so its static .lib uses /MD. The Findfoonathan_memory.cmake
        # glob matches regardless of debug suffix.
        set(_FOONATHAN_BUILD_TYPE "${CMAKE_BUILD_TYPE}")
        if(PROVIZIO_DDS_FORCE_RELEASE_CRT)
            set(_FOONATHAN_BUILD_TYPE "Release")
        endif()
        # A pip package bundles everything its Fast-DDS loads, and nothing installs a foonathan_memory
        # along with it: the static library of the vendored one, linked in, is the only kind it can
        # carry. One found on the system first -- a ROS 2 distribution's, a preinstalled Fast-DDS's --
        # is a shared library the wheel would depend on without containing: working on the machine
        # that built it, and failing to import anywhere else, or there once ROS is no longer sourced.
        # So a pip package takes it from the vendored build only, in both lookups: the one deciding
        # whether to build it (cmake/foonathan_memory) and the one Fast-DDS links it by
        # (cmake/modules/Findfoonathan_memory.cmake, given to its build too).
        set(PROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY OFF)
        if(PYTHON_PIP_PACKAGE)
            set(PROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY ON)
        endif()
        set(_FOONATHAN_CMAKE_ARGS -G "${CMAKE_GENERATOR}" "${CMAKE_CURRENT_SOURCE_DIR}/cmake/foonathan_memory" "-DFOONATHAN_MEMORY_VENDOR_VERSION=${FOONATHAN_MEMORY_VENDOR_VERSION}" "-DCMAKE_BUILD_TYPE=${_FOONATHAN_BUILD_TYPE}"
            "-DPROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY=${PROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY}")
        if(PROVIZIO_DDS_SANITIZER_FLAGS)
            list(APPEND _FOONATHAN_CMAKE_ARGS "-DCMAKE_CXX_FLAGS=${PROVIZIO_DDS_SANITIZER_FLAGS}" "-DCMAKE_C_FLAGS=${PROVIZIO_DDS_SANITIZER_FLAGS}")
        endif()
        execute_process(
            COMMAND "${CMAKE_COMMAND}" ${_FOONATHAN_CMAKE_ARGS}
            WORKING_DIRECTORY "${FOONATHAN_MEMORY_DIR}"
        )
        execute_process(
            COMMAND "${CMAKE_COMMAND}" --build .
            WORKING_DIRECTORY "${FOONATHAN_MEMORY_DIR}"
        )
        set(CMAKE_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake/modules" ${CMAKE_MODULE_PATH})
        find_package(foonathan_memory REQUIRED)
        # Link directory is set by Findfoonathan_memory.cmake based on actual location (lib/lib64/lib32)

        # Fast-DDS (https://github.com/provizio/Fast-DDS)
        set(FAST_DDS_BINARY_DIR "${CMAKE_CURRENT_BINARY_DIR}/fast_dds_build")
        set(FAST_DDS_SOURCE_DIR "${CMAKE_CURRENT_BINARY_DIR}/fast_dds")
        set(FAST_DDS_PREFIX "${CMAKE_CURRENT_BINARY_DIR}")
        set(FAST_DDS_GITHUB_PROJECT "provizio/Fast-DDS")
        set(FAST_DDS_INSTALL_DIR "${FAST_DDS_BINARY_DIR}/install")
        set(_FAST_DDS_MODULE_PATH "${PROJECT_SOURCE_DIR}/cmake/modules")
        if(PROVIZIO_DDS_OPENSSL_MODULE_DIR)
            list(PREPEND _FAST_DDS_MODULE_PATH "${PROVIZIO_DDS_OPENSSL_MODULE_DIR}")
        endif()
        # A list, in the form LIST_SEPARATOR (see ExternalProject_Add below) passes as one argument
        string(REPLACE ";" "|" _FAST_DDS_MODULE_PATH "${_FAST_DDS_MODULE_PATH}")
        set(FAST_DDS_CMAKE_ARGS "-DCMAKE_BUILD_TYPE=${_FAST_DDS_BUILD_TYPE}" "-DCMAKE_INSTALL_PREFIX=${FAST_DDS_INSTALL_DIR}" "-DBUILD_TESTING=OFF" "-DTHIRDPARTY=FORCE" "-DCMAKE_MODULE_PATH=${_FAST_DDS_MODULE_PATH}"
            "-DPROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY=${PROVIZIO_DDS_FOONATHAN_MEMORY_VENDORED_ONLY}")
        # Fast-DDS turns on CMAKE_COMPILE_WARNING_AS_ERROR (its own -Werror / MSVC /WX) for every build
        # except TSan. As a vendored third-party dependency, its internal warnings must never gate our
        # CI: newer toolchains warn on code we don't own (e.g. macos-latest's Apple clang flags a
        # -Wnonnull in Fast-DDS's own TypeObjectRegistry.cpp). Tell the sub-build's CMake to ignore
        # CMAKE_COMPILE_WARNING_AS_ERROR (overrides the project's set(); CMake >= 3.24). provizio_dds's
        # own build is a separate CMake invocation and keeps its -Werror.
        if(NOT CMAKE_VERSION VERSION_LESS "3.24")
            list(APPEND FAST_DDS_CMAKE_ARGS "--compile-no-warning-as-error")
        endif()
        if(NOT WIN32)
            # FAST_DDS_INSTALL_DIR/lib is deliberately NOT appended here: it is where these
            # libraries are installed, so $ORIGIN already resolves to exactly that directory for
            # every one of them, and $ORIGIN/../lib covers an executable installed beside them in
            # bin/. Naming it absolutely as well only bakes this build tree into libraries that
            # install(DIRECTORY) then ships verbatim -- a path that means nothing on any other
            # machine, which is the same fault the rpath above was just cleared of. What is added is
            # PROVIZIO_DDS_PRIVATE_LIB_DIR next to them, where an install keeps the OpenSSL runtime
            # placed next to Fast-DDS apart from the rest of lib/ (see the install rules below) --
            # first, ahead of the libraries' own directory: in a prefix shared with other software
            # that lib/ can hold another OpenSSL of the same name, which would be loaded in place of
            # ours. Nothing else is there to come first. On macOS Fast-DDS would replace the whole
            # value with the absolute path above but for install_rpath_as_given.cmake. The rpath is a
            # ;-list there, passed as one argument in the form LIST_SEPARATOR takes.
            set(_FAST_DDS_INSTALL_RPATH "${RPATH_ORIGIN}/${PROVIZIO_DDS_PRIVATE_LIB_DIR}${RPATH_DIV}${CMAKE_INSTALL_RPATH}")
            string(REPLACE ";" "|" _FAST_DDS_INSTALL_RPATH "${_FAST_DDS_INSTALL_RPATH}")
            list(APPEND FAST_DDS_CMAKE_ARGS "-DCMAKE_INSTALL_RPATH=${_FAST_DDS_INSTALL_RPATH}")
        endif()
        if(PROVIZIO_DDS_SANITIZER_FLAGS)
            list(APPEND FAST_DDS_CMAKE_ARGS "-DCMAKE_CXX_FLAGS=${PROVIZIO_DDS_SANITIZER_FLAGS}" "-DCMAKE_C_FLAGS=${PROVIZIO_DDS_SANITIZER_FLAGS}")
        endif()
        # Fast-DDS looks for OpenSSL itself, and takes it as optional. Left to that, it links whichever
        # one it comes across, which need not be the OpenSSL found above, nor the one the rest of the
        # product links (a Conan-provided one, say) — on Windows, one some installer put on the build
        # machine, such as C:\Program Files\OpenSSL-Win64, whose DLLs no machine the binaries are
        # deployed to has — or, coming across none, builds without TLS. So it is given the one found
        # above: its package's FindOpenSSL (_FAST_DDS_MODULE_PATH), or FindOpenSSL's hints and
        # results, and searches nowhere else; required, so that a hand-over that fails does not
        # quietly build it without TLS. -U first: a build directory configured before still holds
        # what was found there, which would otherwise be taken as found.
        list(APPEND FAST_DDS_CMAKE_ARGS "-UOPENSSL_*" "-ULIB_EAY*" "-USSL_EAY*" "-UOpenSSL_DIR"
            "-DCMAKE_REQUIRE_FIND_PACKAGE_OpenSSL=ON" ${PROVIZIO_DDS_OPENSSL_ARGS})
        # And ahead of every argument, whichever OpenSSL Fast-DDS is given now, what puts back the cache
        # a configure that stopped inside the lookup of an OpenSSL package left (see openssl_package.cmake)
        list(PREPEND FAST_DDS_CMAKE_ARGS "${PROVIZIO_DDS_FAST_DDS_OPENSSL_RECOVERY}")

        # Parse Fast-DDS version once for byproducts and library naming below
        # Prefer FAST_DDS_NUMERIC_VERSION (for branch refs); fall back to parsing
        # FAST_DDS_VERSION (when it's a vX.Y.Z tag).
        string(REGEX REPLACE "^v" "" FAST_DDS_VERSION_STRIPPED "${FAST_DDS_VERSION}")
        string(REGEX MATCH "^[0-9]+\\.[0-9]+" FAST_DDS_MAJOR_MINOR "${FAST_DDS_VERSION_STRIPPED}")
        if(NOT FAST_DDS_MAJOR_MINOR AND FAST_DDS_NUMERIC_VERSION)
            string(REGEX MATCH "^[0-9]+\\.[0-9]+" FAST_DDS_MAJOR_MINOR "${FAST_DDS_NUMERIC_VERSION}")
        endif()
        # Whatever the build type's case, as Fast-DDS's debug postfix applies to the configuration
        # CMake takes it for
        string(TOUPPER "${_FAST_DDS_BUILD_TYPE}" _FAST_DDS_BUILD_TYPE_UPPER)
        if(_FAST_DDS_BUILD_TYPE_UPPER STREQUAL "DEBUG")
            set(FAST_DDS_DEBUG_SUFFIX "d")
        else()
            set(FAST_DDS_DEBUG_SUFFIX "")
        endif()

        # Declare library byproducts so the Ninja generator knows which build
        # rule produces them (required for imported-target file-level deps).
        if(WIN32)
            set(_FAST_DDS_BYPRODUCTS
                "${FAST_DDS_INSTALL_DIR}/lib/fastcdr${FAST_DDS_DEBUG_SUFFIX}-${FAST_CDR_VERSION}.lib"
                "${FAST_DDS_INSTALL_DIR}/lib/fastdds${FAST_DDS_DEBUG_SUFFIX}-${FAST_DDS_MAJOR_MINOR}.lib"
            )
        else()
            set(_FAST_DDS_BYPRODUCTS
                "${FAST_DDS_INSTALL_DIR}/lib/libfastcdr${CMAKE_SHARED_LIBRARY_SUFFIX}"
                "${FAST_DDS_INSTALL_DIR}/lib/libfastdds${CMAKE_SHARED_LIBRARY_SUFFIX}"
            )
        endif()
        # The patches applied to the Fast-DDS sources, each a script in cmake/fast_dds/ with the
        # files it edits: the variable the script takes each one in, and that file's path in the
        # sources. Named here and nowhere else. The PATCH_COMMAND below is made from this list, the
        # patch step re-runs when any of these scripts changes, and test/fast_dds_patches puts every
        # one of them through LF and CRLF sources (see cmake/fast_dds/patch_io.cmake) -- so a script
        # listed here is applied, re-applied and covered, and nothing else has to be kept in step.
        # Each is idempotent, and self-checking: it fails the build rather than guess when the
        # sources are not what it expects.
        set(PROVIZIO_DDS_FAST_DDS_PATCHES
            # Decorate eprosima::SystemInfo::update_interfaces() with FASTDDS_EXPORTED_API so it is
            # reachable in the Windows DLL export table (provizio_dds calls it to refresh Fast-DDS's
            # interface cache on network-recovery resets -- APT-11792). A no-op on Linux / macOS
            # (default visibility already exports it). See the script for why this targeted patch
            # is used instead of CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS (which overflows the 65535-symbol
            # Windows DLL export limit on a library this large).
            "export_system_info.cmake|SYSTEMINFO_HPP=src/cpp/utils/SystemInfo.hpp"
            # Give a process that creates its first participant before any interface has carrier a
            # host id derived from the machine id, instead of the one fixed value Fast-DDS otherwise
            # hands every such process on every host (APT-12250: two radars booted together took
            # each other's shared-memory locators for their own and never heard each other, and a
            # network-recovery rebuild cannot change the id). See the script for the full story.
            "host_id_without_interfaces.cmake|HOST_HPP=src/cpp/utils/Host.hpp"
            # Make ResourceEvent::unregister_timer wait only for the callback of the timer being
            # unregistered, not for the whole timer thread to go idle. As shipped, a thread that holds
            # an endpoint mutex and destroys or recreates a TimedEvent deadlocks with any timer
            # callback that wants that mutex -- the participant-lease reaper does -- and the test
            # process hangs until CTest kills it (eProsima/Fast-DDS#6502, open; caught with both
            # stacks on macos-15-intel and reproduced on Linux). WriterProxy::stop() relied on the
            # wide wait to fence both of its timers, so it is adjusted alongside. See the script for
            # the analysis. Drop it once upstream fixes #6502.
            "resource_event_per_timer_wait.cmake|RESOURCE_EVENT_H=src/cpp/rtps/resources/ResourceEvent.h|RESOURCE_EVENT_CPP=src/cpp/rtps/resources/ResourceEvent.cpp|WRITER_PROXY_CPP=src/cpp/rtps/reader/WriterProxy.cpp"
            # Make the per-topic payload-pool registry lock() its weak_ptr before deciding the pool
            # is alive. As shipped it tests expired() first, and an endpoint on another thread can
            # release the last reference in between, so create_datareader gets a null pool and
            # dereferences it -- the SegFault CI saw in
            # network_recovery_concurrent_make_publisher_during_reset, reproduced deterministically
            # (see the script).
            "topic_payload_pool_registry_lock_first.cmake|REGISTRY_HPP=src/cpp/rtps/history/TopicPayloadPoolRegistry_impl/TopicPayloadPoolRegistry.hpp"
            # Make a writer take its own mutex before it looks up a reader of the same process. As
            # shipped, the intraprocess heartbeat reads the reader proxy's local-reader pointer on the
            # timer thread without it, while deleting the reader or the writer resets that pointer
            # under it, and a reset between the test and the dereference is a null dereference -- the
            # SegFault in network_recovery_concurrent_make_publisher_during_reset, both stacks read
            # from its core dump. Upstream's own fix, eProsima/Fast-DDS#6422 (merged for v3.6.3.0),
            # applied verbatim; drop it once FAST_DDS_VERSION carries that.
            "local_reader_under_writer_mutex.cmake|STATEFUL_WRITER_CPP=src/cpp/rtps/writer/StatefulWriter.cpp|STATELESS_WRITER_CPP=src/cpp/rtps/writer/StatelessWriter.cpp"
            # Make libfastdds keep, on macOS as well, the relative install rpath it is built with
            # (FAST_DDS_CMAKE_ARGS), which Fast-DDS replaces there with this build tree's absolute
            # install directory: shipped as it is, that leaves libfastdds finding its @rpath
            # dependencies -- the OpenSSL placed next to it among them -- in this build tree only. A
            # no-op off Apple. See the script.
            "install_rpath_as_given.cmake|FAST_DDS_CPP_CMAKELISTS=src/cpp/CMakeLists.txt"
            # Make FILTER_DIFFERENT_HOST (which provizio_dds transport_mode::localhost_only sets) also
            # take a remote announcing this machine's id for a participant of this host, as the rest of
            # Fast-DDS does, instead of judging by the host-id bytes of its GUID prefix alone. Those
            # bytes come from whichever interfaces had carrier when each process started, so two
            # processes of one machine started before and after the network came up refused each
            # other as "another host". OR-ed with the old test; see the script for the effects.
            "same_host_by_machine_id.cmake|PDP_SIMPLE_CPP=src/cpp/rtps/builtin/discovery/participant/PDPSimple.cpp"
            # Make the transformation of a same-host participant's address to loopback judge whether the
            # address is this host's from the interfaces as they are now -- refreshing Fast-DDS's interface
            # list, rate-limited, when it lacks the address -- instead of from the list as it was last
            # refreshed, and make those refreshes run one at a time. A process whose last participant was
            # created before the network came up (or before the host's address changed) otherwise took
            # every address a peer started after that announced for another host's, and under
            # transport_mode::localhost_only, confined to loopback, had no way left to reach such a peer: a
            # recorder in the ordinary transport never got a sample. See the script.
            "local_address_by_current_interfaces.cmake|UDP_TRANSPORT_INTERFACE_CPP=src/cpp/rtps/transport/UDPTransportInterface.cpp|SYSTEM_INFO_CPP=src/cpp/utils/SystemInfo.cpp"
        )
        set(PROVIZIO_DDS_FAST_DDS_PATCH_SCRIPTS)
        set(_FAST_DDS_PATCH_COMMAND)
        foreach(_FAST_DDS_PATCH IN LISTS PROVIZIO_DDS_FAST_DDS_PATCHES)
            string(REPLACE "|" ";" _FAST_DDS_PATCH_FIELDS "${_FAST_DDS_PATCH}")
            list(GET _FAST_DDS_PATCH_FIELDS 0 _FAST_DDS_PATCH_SCRIPT)
            list(REMOVE_AT _FAST_DDS_PATCH_FIELDS 0)
            set(_FAST_DDS_PATCH_SCRIPT "${PROJECT_SOURCE_DIR}/cmake/fast_dds/${_FAST_DDS_PATCH_SCRIPT}")
            list(APPEND PROVIZIO_DDS_FAST_DDS_PATCH_SCRIPTS "${_FAST_DDS_PATCH_SCRIPT}")
            # The first script is the PATCH_COMMAND, each one after it a COMMAND of it
            if(_FAST_DDS_PATCH_COMMAND)
                list(APPEND _FAST_DDS_PATCH_COMMAND COMMAND)
            else()
                list(APPEND _FAST_DDS_PATCH_COMMAND PATCH_COMMAND)
            endif()
            list(APPEND _FAST_DDS_PATCH_COMMAND "${CMAKE_COMMAND}")
            foreach(_FAST_DDS_PATCH_FILE IN LISTS _FAST_DDS_PATCH_FIELDS)
                string(REGEX REPLACE "^([A-Z_]+)=(.+)$" "-D\\1=<SOURCE_DIR>/\\2" _FAST_DDS_PATCH_FILE "${_FAST_DDS_PATCH_FILE}")
                list(APPEND _FAST_DDS_PATCH_COMMAND "${_FAST_DDS_PATCH_FILE}")
            endforeach()
            list(APPEND _FAST_DDS_PATCH_COMMAND -P "${_FAST_DDS_PATCH_SCRIPT}")
        endforeach()

        ExternalProject_Add(libfast_dds
            GIT_REPOSITORY "https://github.com/${FAST_DDS_GITHUB_PROJECT}.git"
            GIT_TAG "${FAST_DDS_VERSION}"
            # Shallow: the ref is a tag and nothing here derives anything from git history
            # (no git describe), so a full clone of a repository this size only buys a longer
            # transfer — the window in which a runner's network can stall it. A macOS runner
            # lost DNS partway through this very clone and failed the job; CMake's three
            # built-in retries have no backoff, so all three failed with it. Measured on this
            # repository: 194 MiB of history down to 9.1 MiB, cloned in seconds.
            #
            # NOTE: a shallow clone truncates history to depth 1 and then checks GIT_TAG out of
            # what was fetched, so the ref has to be a branch or tag — CMake documents a commit
            # hash as not allowed with GIT_SHALLOW. Pinning FAST_DDS_VERSION to a raw SHA means
            # dropping this with it.
            GIT_SHALLOW TRUE
            UPDATE_COMMAND ""
            # The patches listed above, in order
            ${_FAST_DDS_PATCH_COMMAND}
            PREFIX "${FAST_DDS_PREFIX}"
            SOURCE_DIR "${FAST_DDS_SOURCE_DIR}"
            BINARY_DIR "${FAST_DDS_BINARY_DIR}"
            LIST_SEPARATOR "|"
            CMAKE_ARGS ${FAST_DDS_CMAKE_ARGS}
            BUILD_BYPRODUCTS ${_FAST_DDS_BYPRODUCTS}
        )

        # Re-run the patch step when any of the scripts above changes. ExternalProject stamps a
        # step against its COMMAND LINE, and those lines name the scripts by path -- so editing
        # a script's contents left the stamp valid and the step skipped, and an already
        # configured tree kept whatever the previous revision had written into it. That is how a
        # corrected patch silently fails to reach an existing build (the scripts are idempotent,
        # so re-running is free where nothing changed).
        #
        # Re-running is necessary but not sufficient, and only resource_event_per_timer_wait.cmake
        # is structurally covered for the rest: it carries a _revision / _revision_marker pair and
        # migrates every file it writes, so a bump reaches an existing tree. The others detect
        # "patched" by a bare marker, which cannot tell one revision's text from another's -- fine
        # while their text never changes, which is why each of them says at its marker what to add
        # before changing it. patch_io.cmake is no patch of its own, but every script reads and
        # writes the sources through it.
        ExternalProject_Add_StepDependencies(libfast_dds patch
            ${PROVIZIO_DDS_FAST_DDS_PATCH_SCRIPTS}
            "${PROJECT_SOURCE_DIR}/cmake/fast_dds/patch_io.cmake"
        )
        if(PROVIZIO_DDS_OPENSSL_MODULE_DIR)
            # The FindOpenSSL given to Fast-DDS is an input of its configure that its arguments do not
            # show: when it changes (OpenSSL found as another package), an existing build has to
            # configure again for Fast-DDS to link that one. configure_file() rewrites it only when
            # its text changes, which includes a package location, a lookup result or a value given on
            # the command line first cached after it was written (see openssl_package.cmake).
            ExternalProject_Add_StepDependencies(libfast_dds configure
                "${PROVIZIO_DDS_OPENSSL_MODULE_DIR}/FindOpenSSL.cmake")
        endif()
        # The shared OpenSSL libraries Fast-DDS loads go next to its own, where the loader looks for
        # them ahead of the system's directories, so that it loads the OpenSSL Fast-DDS was built
        # against rather than another of the same name: built against 3.6, say, and run on the
        # distribution's 3.0. From there the Python package and a consumer's build tree take them
        # along as they are, and the install below into lib/${PROVIZIO_DDS_PRIVATE_LIB_DIR}, out of
        # the way of every other program (see PROVIZIO_DDS_PRIVATE_LIB_DIR). Which ones is read from
        # Fast-DDS's installed libraries (see openssl_runtime.cmake), after the fact, so that it is
        # what they do load: on Windows the OpenSSL DLLs they import, the DLL search starting in the
        # executable's directory; on Linux those they look up by SONAME, through their $ORIGIN and
        # $ORIGIN/${PROVIZIO_DDS_PRIVATE_LIB_DIR} RUNPATH (which LD_LIBRARY_PATH, or a library of the
        # same SONAME loaded already, still comes before), unless found in the system's directories,
        # where the loader looks anyway; on macOS those they name by an install name relative to
        # their rpath, through the same entries of it, which Fast-DDS keeps there only thanks to
        # install_rpath_as_given.cmake, or to themselves (@loader_path/), which the step makes
        # @rpath/ ones, as an install puts the two apart; while one named by an absolute path
        # (Homebrew's) is loaded from that path whatever lies next to Fast-DDS. A static OpenSSL is
        # loaded as none. The step runs whatever it finds, to remove what an earlier configuration
        # placed there.
        set(_OPENSSL_SYSTEM_DIRS)
        set(_OPENSSL_RELINK_TOOL)
        set(_OPENSSL_CODESIGN_TOOL)
        if(WIN32)
            set(_OPENSSL_RUNTIME_DESTINATION "${FAST_DDS_INSTALL_DIR}/bin")
            get_filename_component(_OPENSSL_MSVC_TOOLS_DIR "${CMAKE_LINKER}" DIRECTORY)
            find_program(PROVIZIO_DDS_DUMPBIN dumpbin HINTS "${_OPENSSL_MSVC_TOOLS_DIR}")
            set(_OPENSSL_RUNTIME_TOOL "${PROVIZIO_DDS_DUMPBIN}")
            set(_OPENSSL_RUNTIME_TOOL_KIND dumpbin)
        else()
            set(_OPENSSL_RUNTIME_DESTINATION "${FAST_DDS_INSTALL_DIR}/lib")
            if(APPLE)
                set(_OPENSSL_RUNTIME_TOOL "${CMAKE_OTOOL}")
                if(NOT _OPENSSL_RUNTIME_TOOL)
                    find_program(PROVIZIO_DDS_OTOOL otool)
                    set(_OPENSSL_RUNTIME_TOOL "${PROVIZIO_DDS_OTOOL}")
                endif()
                set(_OPENSSL_RUNTIME_TOOL_KIND otool)
                # To make what Fast-DDS names @loader_path/ name @rpath/, and sign it again (see
                # openssl_runtime.cmake)
                set(_OPENSSL_RELINK_TOOL "${CMAKE_INSTALL_NAME_TOOL}")
                if(NOT _OPENSSL_RELINK_TOOL)
                    find_program(PROVIZIO_DDS_INSTALL_NAME_TOOL install_name_tool)
                    set(_OPENSSL_RELINK_TOOL "${PROVIZIO_DDS_INSTALL_NAME_TOOL}")
                endif()
                find_program(PROVIZIO_DDS_CODESIGN codesign)
                if(PROVIZIO_DDS_CODESIGN)
                    set(_OPENSSL_CODESIGN_TOOL "${PROVIZIO_DDS_CODESIGN}")
                endif()
            else()
                set(_OPENSSL_RUNTIME_TOOL "${CMAKE_READELF}")
                if(NOT _OPENSSL_RUNTIME_TOOL)
                    find_program(PROVIZIO_DDS_READELF NAMES readelf llvm-readelf)
                    set(_OPENSSL_RUNTIME_TOOL "${PROVIZIO_DDS_READELF}")
                endif()
                set(_OPENSSL_RUNTIME_TOOL_KIND readelf)
                set(_OPENSSL_SYSTEM_DIRS ${CMAKE_PLATFORM_IMPLICIT_LINK_DIRECTORIES} ${CMAKE_C_IMPLICIT_LINK_DIRECTORIES}
                    ${CMAKE_CXX_IMPLICIT_LINK_DIRECTORIES})
            endif(APPLE)
        endif(WIN32)
        if(NOT _OPENSSL_RUNTIME_TOOL)
            message(WARNING "No ${_OPENSSL_RUNTIME_TOOL_KIND} was found to tell which OpenSSL libraries Fast-DDS loads, "
                "so none is placed next to it: a shared OpenSSL must be where the loader finds it by itself")
            set(_OPENSSL_RUNTIME_TOOL)
        endif()
        # Inputs of the step besides the script, which no reinstall of Fast-DDS would follow: the
        # libraries it could place, but the system's, which it places none of. Only files that are
        # there, since a missing input would fail the build (a dangling link). And globbed with
        # CONFIGURE_DEPENDS, so that the build itself notices when that set changes -- an OpenSSL
        # upgraded, moved or uninstalled since this configure -- and configures again, dropping the
        # file gone from the inputs: an input that is no longer there fails every build with "missing
        # and no known rule to make it", and nothing else would ever configure the tree again.
        set(_OPENSSL_SYSTEM_DIRS_REAL)
        foreach(_OPENSSL_SYSTEM_DIR IN LISTS _OPENSSL_SYSTEM_DIRS)
            get_filename_component(_OPENSSL_SYSTEM_DIR "${_OPENSSL_SYSTEM_DIR}" REALPATH)
            list(APPEND _OPENSSL_SYSTEM_DIRS_REAL "${_OPENSSL_SYSTEM_DIR}")
        endforeach()
        if(WIN32)
            set(_OPENSSL_RUNTIME_PATTERNS "libssl*.dll" "libcrypto*.dll")
        elseif(APPLE)
            set(_OPENSSL_RUNTIME_PATTERNS "libssl.*dylib" "libcrypto.*dylib")
        else()
            set(_OPENSSL_RUNTIME_PATTERNS "libssl.so*" "libcrypto.so*")
        endif()
        set(_OPENSSL_RUNTIME_INPUTS)
        foreach(_OPENSSL_RUNTIME_DIR IN LISTS PROVIZIO_DDS_OPENSSL_RUNTIME_DIRS)
            get_filename_component(_OPENSSL_RUNTIME_DIR_REAL "${_OPENSSL_RUNTIME_DIR}" REALPATH)
            if(NOT _OPENSSL_RUNTIME_DIR_REAL IN_LIST _OPENSSL_SYSTEM_DIRS_REAL)
                provizio_dds_glob_escape(_OPENSSL_RUNTIME_DIR_PATTERN "${_OPENSSL_RUNTIME_DIR}")
                foreach(_OPENSSL_RUNTIME_PATTERN IN LISTS _OPENSSL_RUNTIME_PATTERNS)
                    file(GLOB _OPENSSL_RUNTIME_DIR_FILES CONFIGURE_DEPENDS
                        "${_OPENSSL_RUNTIME_DIR_PATTERN}/${_OPENSSL_RUNTIME_PATTERN}")
                    foreach(_OPENSSL_RUNTIME_FILE IN LISTS _OPENSSL_RUNTIME_DIR_FILES)
                        if(EXISTS "${_OPENSSL_RUNTIME_FILE}")
                            list(APPEND _OPENSSL_RUNTIME_INPUTS "${_OPENSSL_RUNTIME_FILE}")
                        endif()
                    endforeach()
                endforeach()
            endif()
        endforeach()
        string(REPLACE ";" "|" _OPENSSL_RUNTIME_SEARCH_DIRS "${PROVIZIO_DDS_OPENSSL_RUNTIME_DIRS}")
        string(REPLACE ";" "|" _OPENSSL_SYSTEM_DIRS "${_OPENSSL_SYSTEM_DIRS}")
        ExternalProject_Add_Step(libfast_dds openssl_runtime
            COMMENT "Placing the OpenSSL runtime Fast-DDS loads next to it"
            COMMAND "${CMAKE_COMMAND}" "-DDESTINATION=${_OPENSSL_RUNTIME_DESTINATION}"
                "-DSEARCH_DIRS=${_OPENSSL_RUNTIME_SEARCH_DIRS}" "-DSYSTEM_DIRS=${_OPENSSL_SYSTEM_DIRS}"
                "-DTOOL=${_OPENSSL_RUNTIME_TOOL}" "-DTOOL_KIND=${_OPENSSL_RUNTIME_TOOL_KIND}"
                "-DRELINK_TOOL=${_OPENSSL_RELINK_TOOL}" "-DCODESIGN_TOOL=${_OPENSSL_CODESIGN_TOOL}"
                -P "${PROJECT_SOURCE_DIR}/cmake/fast_dds/openssl_runtime.cmake"
            DEPENDEES install
            DEPENDS "${PROJECT_SOURCE_DIR}/cmake/fast_dds/openssl_runtime.cmake" ${_OPENSSL_RUNTIME_INPUTS}
        )
        link_directories("${FAST_DDS_INSTALL_DIR}/lib/")

        # On Windows, installed libraries have versioned names (e.g. fastdds-3.6.lib).
        # Debug builds add a 'd' suffix (e.g. fastddsd-3.6.lib).
        # Version variables (FAST_DDS_VERSION_STRIPPED, FAST_DDS_MAJOR_MINOR, FAST_DDS_DEBUG_SUFFIX)
        # are parsed above, shared with the byproducts block.
        provizio_dds_create_fast_dds_imported_targets(
            INSTALL_DIR "${FAST_DDS_INSTALL_DIR}"
            FAST_DDS_MAJOR_MINOR "${FAST_DDS_MAJOR_MINOR}"
            FAST_CDR_VERSION "${FAST_CDR_VERSION}"
            DEBUG_SUFFIX "${FAST_DDS_DEBUG_SUFFIX}"
        )

        set(FAST_DDS_DEPENDENCIES libfast_dds)
        set(FAST_DDS_INCLUDE_DIRS "${FAST_DDS_INSTALL_DIR}/include/")
    endif(LOOK_FOR_FAST_DDS AND fastcdr_FOUND AND fastdds_FOUND)

    # Resolve provizio_dds_idls (https://github.com/provizio/provizio_dds_idls)
    FetchContent_Declare(provizio_dds_idls
        GIT_REPOSITORY "https://github.com/provizio/provizio_dds_idls"
        GIT_TAG "${PROVIZIO_DDS_IDLS_VERSION}"
        # Tag, no git-history consumer — see the note on libfast_dds above, including why a
        # SHA pin would have to drop this.
        GIT_SHALLOW TRUE
    )
    FetchContent_Populate(provizio_dds_idls)

    set(PROVIZIO_DDS_IDLS_SRC_DIR "${provizio_dds_idls_SOURCE_DIR}/provizio_dds_idls_fastdds")
    provizio_dds_glob_escape(PROVIZIO_DDS_IDLS_SRC_PATTERN "${PROVIZIO_DDS_IDLS_SRC_DIR}")
    file(GLOB_RECURSE PROVIZIO_DDS_IDLS "${PROVIZIO_DDS_IDLS_SRC_PATTERN}/*.cxx")
    file(WRITE "${PROVIZIO_DDS_IDLS_SRC_DIR}/.clang-tidy" "${CLANG_TIDY_DISABLE}") # No static analysis in autogenerated code

    set(CMAKE_POSITION_INDEPENDENT_CODE ON)

    # provizio_dds_types library
    add_library(provizio_dds_types SHARED ${PROVIZIO_DDS_IDLS})

    if(WIN32)
        target_compile_definitions(provizio_dds_types PRIVATE EPROSIMA_USER_DLL_EXPORT)
        # Disable eProsima auto-linking (#pragma comment(lib, ...)) — linking is handled by CMake.
        # EPROSIMA_ALL_DYN_LINK enables __declspec(dllimport) for fastdds/fastcdr shared libraries.
        target_compile_definitions(provizio_dds_types PUBLIC EPROSIMA_ALL_NO_LIB EPROSIMA_ALL_DYN_LINK)
    endif(WIN32)

    if(FAST_DDS_DEPENDENCIES)
        add_dependencies(provizio_dds_types ${FAST_DDS_DEPENDENCIES})
    endif(FAST_DDS_DEPENDENCIES)

    # generated_include/ hosts headers configure_file'd from cmake/*.h.in below
    # (e.g. provizio/dds/known_types_dispatcher.h, autogenerated from the
    # consumed provizio_dds_idls's *PubSubTypes.hpp set). Expose it on the same
    # PUBLIC include path as include/ so consumers see one logical
    # provizio/dds/ namespace regardless of which headers are generated.
    target_include_directories(provizio_dds_types SYSTEM PUBLIC
        include
        "$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}/generated_include>"
        ${PROVIZIO_DDS_IDLS_SRC_DIR}
        ${FAST_DDS_INCLUDE_DIRS})
    target_link_libraries(provizio_dds_types PUBLIC ${FASTDDS_LIB} ${FASTCDR_LIB})
    # PROVIZIO_DDS_TYPES_EXPORTS is not currently consumed by any header macro
    # (generated IDL code uses EPROSIMA_USER_DLL_EXPORT instead), but is set for
    # forward compatibility if a PROVIZIO_DDS_TYPES_API macro is added later.
    set_target_properties(provizio_dds_types PROPERTIES DEFINE_SYMBOL "PROVIZIO_DDS_TYPES_EXPORTS")

    # Generate the visit_known_type<V>() dispatcher from whichever *PubSubTypes.hpp
    # headers the consumed provizio_dds_idls version ships, so the dispatcher
    # auto-tracks IDL additions without a maintained hand-list. CONFIGURE_DEPENDS
    # regenerates on next build when the set of shipped headers changes.
    file(GLOB_RECURSE _PROVIZIO_DDS_PUBSUBTYPE_HEADERS_REL
         RELATIVE "${PROVIZIO_DDS_IDLS_SRC_DIR}"
         CONFIGURE_DEPENDS
         "${PROVIZIO_DDS_IDLS_SRC_PATTERN}/*PubSubTypes.hpp")
    list(SORT _PROVIZIO_DDS_PUBSUBTYPE_HEADERS_REL)
    set(KNOWN_TYPES_INCLUDES "")
    set(KNOWN_TYPES_DISPATCH_BRANCHES "")
    foreach(_HDR IN LISTS _PROVIZIO_DDS_PUBSUBTYPE_HEADERS_REL)
        # The dispatcher is generated from the *contents* of these headers (class names are
        # read out via file(READ) below), but CONFIGURE_DEPENDS on the glob only re-runs CMake
        # when the *set* of matching files changes — not when a header's contents change (e.g.
        # an IDL regeneration that edits an existing header without adding/removing files). List
        # each header as a configure dependency so a content change also triggers a reconfigure
        # and regenerates the dispatcher, keeping incremental builds correct.
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
                     "${PROVIZIO_DDS_IDLS_SRC_DIR}/${_HDR}")
        string(APPEND KNOWN_TYPES_INCLUDES "#include <${_HDR}>\n")
        # Namespace comes from the directory part of the path:
        # std_msgs/msg/StringPubSubTypes.hpp -> "std_msgs::msg".
        get_filename_component(_HDR_DIR "${_HDR}" DIRECTORY)
        string(REPLACE "/" "::" _HDR_NAMESPACE "${_HDR_DIR}")
        # Class names come from reading the header — one .msg header declares
        # one `class XxxPubSubType`, one .srv header declares two
        # (`Xxx_RequestPubSubType` + `Xxx_ResponsePubSubType`), so filename-to-
        # classname doesn't work. The regex matches every top-level PubSubType
        # class declaration regardless of count.
        file(READ "${PROVIZIO_DDS_IDLS_SRC_DIR}/${_HDR}" _HDR_CONTENT)
        string(REGEX MATCHALL "class[ \t]+[A-Za-z0-9_]+PubSubType[ \t]*:"
               _CLASS_DECLS "${_HDR_CONTENT}")
        foreach(_DECL IN LISTS _CLASS_DECLS)
            string(REGEX REPLACE "class[ \t]+([A-Za-z0-9_]+PubSubType)[ \t]*:"
                   "\\1" _CLASS_NAME "${_DECL}")
            # Comparison is against the cached wire-format name (computed once
            # per type by detail::known_type_wire_name), not against a literal
            # — service types and namespace-mangled names follow conventions
            # that aren't trivially derivable from the C++ class name, so we
            # let the type itself answer.
            string(APPEND KNOWN_TYPES_DISPATCH_BRANCHES
                   "        if (type_name == detail::known_type_wire_name<::${_HDR_NAMESPACE}::${_CLASS_NAME}>()) {\n"
                   "            std::forward<visitor>(v).template operator()<::${_HDR_NAMESPACE}::${_CLASS_NAME}>();\n"
                   "            return true;\n"
                   "        }\n")
        endforeach()
    endforeach()
    # Modern CMake's configure_file() creates non-existent output directories, but the
    # declared minimum here is 3.15 where that isn't guaranteed — create the directory
    # explicitly so a clean build tree configures reliably on every supported CMake.
    file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/generated_include/provizio/dds")
    configure_file(
        "${CMAKE_CURRENT_SOURCE_DIR}/cmake/known_types_dispatcher.h.in"
        "${CMAKE_CURRENT_BINARY_DIR}/generated_include/provizio/dds/known_types_dispatcher.h"
        @ONLY)

    # provizio_dds library
    set(PROVIZIO_DDS_SOURCES
        src/network_recovery_coordinator.cpp
        src/accumulation.cpp
        src/address_snapshot_env.cpp
        src/detail/localization_filter.cpp
        src/domain_participant.cpp
        src/logging.cpp
        src/network_recovery.cpp
        src/point_cloud2.cpp
        src/qos_defaults_checks.cpp
        src/request_response.cpp
        src/shm_cleanup.cpp
        src/topic.cpp
        src/vpn_interfaces.cpp
    )
    # Per-platform network monitoring + address-snapshot backends. Each .cpp is
    # gated internally by the matching #ifdef so the build can also tolerate the
    # files being unconditionally listed; we still split per platform here so a
    # CMake regeneration on the wrong OS surfaces an obvious missing-file message.
    if(WIN32)
        list(APPEND PROVIZIO_DDS_SOURCES
            src/address_snapshot_windows.cpp
            src/network_monitor_windows.cpp
        )
    elseif(APPLE)
        list(APPEND PROVIZIO_DDS_SOURCES
            src/address_snapshot_macos.cpp
            src/network_monitor_macos.cpp
        )
    else()
        list(APPEND PROVIZIO_DDS_SOURCES
            src/address_snapshot_linux.cpp
            src/network_monitor_linux.cpp
        )
    endif()
    add_library(provizio_dds SHARED ${PROVIZIO_DDS_SOURCES})
    target_link_libraries(provizio_dds PUBLIC provizio_dds_types ${FASTDDS_LIB} ${FASTCDR_LIB})
    # /bigobj is required on MSVC for any consumer translation unit that
    # includes the generated provizio/dds/known_types_dispatcher.h — the
    # dispatcher templates over every PubSubType the consumed
    # provizio_dds_idls version ships and easily pushes the default
    # 65535-section COFF object-file limit (fatal error C1128). Apply via
    # INTERFACE on provizio_dds_types — the target whose PUBLIC include path
    # carries the dispatcher header — so EVERY consumer that can include it gets
    # the option transparently, whether it links provizio_dds_types directly or
    # links provizio_dds (which links provizio_dds_types PUBLIC, propagating the
    # option). Harmless on TUs that don't include the dispatcher; /bigobj only
    # permits a larger object file.
    target_compile_options(provizio_dds_types INTERFACE $<$<CXX_COMPILER_ID:MSVC>:/bigobj>)
    set_target_properties(provizio_dds PROPERTIES DEFINE_SYMBOL "PROVIZIO_DDS_EXPORTS")
    # PROVIZIO_DDS_ENABLE_TESTS is no longer needed as a compile definition:
    # the test-only entry points on the network_recovery_coordinator are now
    # always part of the ABI (gated behind a different compile flag would
    # change the class layout between consumers built with and without it,
    # causing memory corruption on mismatch). The methods are documented as
    # test-only and unconditional.

    # Installation config
    install(
        TARGETS provizio_dds provizio_dds_types
        RUNTIME DESTINATION bin
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib)
    install(DIRECTORY include/provizio DESTINATION include)
    # The generated dispatcher header lives outside include/ (it depends on the
    # consumed provizio_dds_idls catalogue, regenerated at configure time), but
    # ships at the same install path consumers expect:
    # <prefix>/include/provizio/dds/known_types_dispatcher.h.
    install(FILES
        "${CMAKE_CURRENT_BINARY_DIR}/generated_include/provizio/dds/known_types_dispatcher.h"
        DESTINATION include/provizio/dds)
    install(DIRECTORY "${PROVIZIO_DDS_IDLS_SRC_DIR}/" DESTINATION include
            FILES_MATCHING PATTERN "*.h" PATTERN "*.hpp" PATTERN "*.ipp")

    # IDL .h -> .hpp backward-compat shims.
    # provizio_dds_idls v2.0.0 (Fast-DDS-Gen v4) renamed generated headers from
    # *.h to *.hpp. Downstream C++ code that still includes the pre-v2.0.0 .h
    # spelling would otherwise fail to compile. Generate matching .h files at
    # install time, each containing a single #include of the .hpp sibling, so
    # the rename is transparent to consumers without modifying provizio_dds_idls
    # itself. Files (not symlinks) for cross-platform reliability — Windows
    # symbolic-link creation requires admin / developer-mode privileges that
    # an end-user install cannot assume, and CMake's file(CREATE_LINK) does
    # not silently fall back to a copy. The shims are tiny (~150 bytes each)
    # and live only in the installed tree; the upstream IDL repo and our
    # build tree are untouched.
    install(CODE "set(_provizio_dds_idl_src_dir [==[${PROVIZIO_DDS_IDLS_SRC_DIR}]==])
        include([==[${PROJECT_SOURCE_DIR}/cmake/glob_escape.cmake]==])")
    install(CODE [=[
        provizio_dds_glob_escape(_provizio_dds_idl_src_pattern "${_provizio_dds_idl_src_dir}")
        file(GLOB_RECURSE _provizio_dds_idl_hpp
             RELATIVE "${_provizio_dds_idl_src_dir}"
             "${_provizio_dds_idl_src_pattern}/*.hpp")
        list(LENGTH _provizio_dds_idl_hpp _provizio_dds_idl_count)
        message(STATUS
            "provizio_dds: generating ${_provizio_dds_idl_count} .h compat "
            "shims for renamed IDL headers under ${_provizio_dds_install_root}/include")
        foreach(_rel ${_provizio_dds_idl_hpp})
            string(REGEX REPLACE "\\.hpp$" ".h" _rel_h "${_rel}")
            get_filename_component(_hpp_basename "${_rel}" NAME)
            set(_out "${_provizio_dds_install_root}/include/${_rel_h}")
            if(NOT EXISTS "${_out}")
                file(WRITE "${_out}"
                    "// Auto-generated by provizio_dds install for backwards source\n"
                    "// compatibility -- provizio_dds_idls v2.0.0 renamed generated\n"
                    "// headers from *.h to *.hpp when Fast-DDS-Gen v4 changed its\n"
                    "// default extension. Existing code that includes the old .h\n"
                    "// spelling keeps compiling via this shim.\n"
                    "#include \"${_hpp_basename}\"\n")
            endif()
        endforeach()
    ]=])

    if(FAST_DDS_INSTALL_DIR)
        install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/include/" DESTINATION include)
        # Install only library files — exclude cmake configs, scripts, and executables.
        # PATTERN "cmake" EXCLUDE prevents empty lib/cmake/ directories from being created
        # (FILES_MATCHING alone still creates the directory structure).
        if(WIN32)
            install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/lib/" DESTINATION lib
                FILES_MATCHING PATTERN "*.lib" PATTERN "cmake" EXCLUDE)
            install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/bin/" DESTINATION bin
                FILES_MATCHING PATTERN "*.dll")
        else()
            # The OpenSSL runtime the openssl_runtime step placed next to Fast-DDS goes where an
            # install keeps it apart (see PROVIZIO_DDS_PRIVATE_LIB_DIR)
            install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/lib/" DESTINATION lib
                FILES_MATCHING PATTERN "*.so*" PATTERN "*.dylib*" PATTERN "cmake" EXCLUDE
                ${PROVIZIO_DDS_OPENSSL_RUNTIME_EXCLUDES})
            provizio_dds_install_openssl_runtime("${FAST_DDS_INSTALL_DIR}/lib")
        endif(WIN32)
    endif(FAST_DDS_INSTALL_DIR)

    # Python
    if(PYTHON_BINDINGS)
        message(STATUS "Configuring Python bindings...")

        # Python3
        if(POLICY CMP0094)
            cmake_policy(SET CMP0094 NEW)
        endif()

        find_package(Python3 COMPONENTS Interpreter Development REQUIRED)
        set(PYTHON_INCLUDE_PATH ${Python3_INCLUDE_DIRS})
        set(PYTHON_EXECUTABLE ${Python3_EXECUTABLE})
        set(PYTHON_LIBRARIES ${Python3_LIBRARIES})
        include_directories(SYSTEM ${PYTHON_INCLUDE_PATH})

        # SWIG: use standard target name.
        if(POLICY CMP0078)
            cmake_policy(SET CMP0078 NEW)
        endif()

        # SWIG: use SWIG_MODULE_NAME property.
        if(POLICY CMP0086)
            cmake_policy(SET CMP0086 NEW)
        endif()

        # SWIG: the first on the search path, whatever it is named, and the library of the one found
        # (see cmake/python_bindings/swig_lookup.cmake)
        provizio_dds_find_swig()
        include(${SWIG_USE_FILE})
        set(CMAKE_SWIG_FLAGS "")

        if("${SWIG_VERSION}" VERSION_LESS "4.0")
            message(FATAL_ERROR "SWIG 4.0 or newer is required, but ${SWIG_VERSION} found (${SWIG_EXECUTABLE})! "
                "Install a newer one, and point SWIG_EXECUTABLE at it if another comes first.")
        endif("${SWIG_VERSION}" VERSION_LESS "4.0")

        # Python 3.14 changed PyHeapTypeObject layout (ht_token slot); SWIG 4.4+ is required
        if("${Python3_VERSION}" VERSION_GREATER_EQUAL "3.14" AND "${SWIG_VERSION}" VERSION_LESS "4.4")
            message(FATAL_ERROR "SWIG 4.4 or newer is required for Python ${Python3_VERSION}, but ${SWIG_VERSION} found "
                "(${SWIG_EXECUTABLE})! Install a newer one, and point SWIG_EXECUTABLE at it if another comes first.")
        endif()

        include_directories(SYSTEM ${FAST_DDS_INCLUDE_DIRS})

        # Resolve Fast-DDS-python
        FetchContent_Declare(fast_dds_python
            GIT_REPOSITORY "https://github.com/provizio/Fast-DDS-python"
            GIT_TAG "${FAST_DDS_PYTHON_VERSION}"
            # Tag, no git-history consumer — see the note on libfast_dds above, including why
            # a SHA pin would have to drop this.
            GIT_SHALLOW TRUE
        )
        FetchContent_Populate(fast_dds_python)

        # Patch fast_dds_python to use stdlib sysconfig instead of removed distutils (Python 3.12+)
        set(FASTDDS_PYTHON_SWIG_CMAKE_FILE "${fast_dds_python_SOURCE_DIR}/fastdds_python/src/swig/CMakeLists.txt")
        file(READ "${FASTDDS_PYTHON_SWIG_CMAKE_FILE}" FASTDDS_PYTHON_SWIG_CMAKE_CONTENT)
        string(REGEX REPLACE
            [=[from distutils import sysconfig; print\(sysconfig\.get_python_lib\(plat_specific=True, prefix='([^']*)' \) \)]=]
            [=[import sysconfig; print(sysconfig.get_path('platlib', vars={'base': '\1', 'platbase': '\1'}))]=]
            FASTDDS_PYTHON_SWIG_CMAKE_CONTENT "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}")
        # Strip the whitespace inside the upstream
        #   $<IF:$<BOOL:${USE_PYTHON_STABLE_ABI}>, Python3::SABIModule, Python3::Module>
        # generator expression. CMake < 3.27 keeps the leading spaces in the
        # branch results, producing literal target names like " Python3::Module"
        # that fail to resolve ("Target ... links to target 'Python3::Module>'").
        # ROS 2 humble's docker image ships CMake 3.22, so the unfixed form
        # blocks the compatibility build.
        #
        # `\${USE_PYTHON_STABLE_ABI}` is escaped so the patched downstream
        # CMakeLists.txt still evaluates *its own* variable when Fast-DDS-
        # python is configured. Without the escape, `${USE_PYTHON_STABLE_ABI}`
        # would expand here (where the variable is undefined), permanently
        # baking in the `Python3::Module` branch and disabling the stable-ABI
        # option for downstream builds.
        string(REGEX REPLACE
            "\\$<IF:\\$<BOOL:\\$\\{USE_PYTHON_STABLE_ABI\\}>, *Python3::SABIModule, *Python3::Module>"
            "\$<IF:\$<BOOL:\${USE_PYTHON_STABLE_ABI}>,Python3::SABIModule,Python3::Module>"
            FASTDDS_PYTHON_SWIG_CMAKE_CONTENT "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}")
        # Fail closed: if a future FAST_DDS_PYTHON_VERSION bump shifts this text, the
        # REGEX above silently no-ops and the CMake<3.27 / ROS 2 humble build regresses
        # to the unresolvable " Python3::Module>" target. Assert the collapsed form is
        # present afterwards (true whether we just produced it or upstream already ships
        # it) rather than that the replace changed something: the patched file is written
        # back and persists, so a "did it change?" check would FATAL on every re-configure.
        string(FIND "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}"
            "\$<IF:\$<BOOL:\${USE_PYTHON_STABLE_ABI}>,Python3::SABIModule,Python3::Module>"
            _stable_abi_genexpr_pos)
        if(_stable_abi_genexpr_pos EQUAL -1)
            message(FATAL_ERROR
                "Fast-DDS-python ${FAST_DDS_PYTHON_VERSION}: the Python3 SABIModule/Module generator-expression "
                "patch did not produce the expected collapsed form -- upstream text has likely changed. Update the "
                "REGEX REPLACE in CMakeLists.txt or the CMake 3.22 / ROS 2 humble compatibility build will break.")
        endif()
        # Don't set SWIGWORDSIZE64 on macOS. Upstream defines it on every
        # 64-bit UNIX, which makes SWIG treat `long` as the native 64-bit
        # integer — fine on Linux where `uint64_t` is `unsigned long`, but
        # broken on macOS where `uint64_t` is `unsigned long long`. With
        # the macro set on macOS, SWIG generates wrapper code that
        # alternates between `std::vector<uint64_t>` (==
        # `std::vector<unsigned long long>`) and `std::vector<unsigned
        # long>`, and the C++ compiler then rejects the mismatched
        # pointer/iterator conversions (no implicit conversion between
        # the two `vector<>` instantiations, even though the elements are
        # the same size). Skipping the macro on APPLE matches what we
        # already do for our own provizio_dds_python_types target.
        string(REGEX REPLACE
            "if\\(UNIX AND CMAKE_SIZEOF_VOID_P EQUAL 8\\)"
            "if(UNIX AND NOT APPLE AND CMAKE_SIZEOF_VOID_P EQUAL 8)"
            FASTDDS_PYTHON_SWIG_CMAKE_CONTENT "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}")
        # Fail closed (see the generator-expression patch above): assert the macOS guard
        # is present after patching so a future upstream text shift surfaces here instead
        # of as a macOS-only std::vector<unsigned long> vs <unsigned long long> wrapper-
        # compile failure.
        string(FIND "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}"
            "if(UNIX AND NOT APPLE AND CMAKE_SIZEOF_VOID_P EQUAL 8)"
            _swigwordsize_guard_pos)
        if(_swigwordsize_guard_pos EQUAL -1)
            message(FATAL_ERROR
                "Fast-DDS-python ${FAST_DDS_PYTHON_VERSION}: the SWIGWORDSIZE64 macOS-guard patch did not "
                "produce the expected 'NOT APPLE' form -- upstream text has likely changed. Update the "
                "REGEX REPLACE in CMakeLists.txt or macOS wrapper compilation will regress.")
        endif()
        # Remove cmake config/export install rules from fastdds_python (not needed at runtime, and
        # they install cmake files under lib/cmake/ that we don't want in the package)
        # 1. Remove "EXPORT <name>-targets" line from install(TARGETS) so it doesn't generate export sets
        string(REGEX REPLACE "    EXPORT [^\n]*\n" "" FASTDDS_PYTHON_SWIG_CMAKE_CONTENT "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}")
        # 2. Truncate everything from "export(TARGETS" onward (cmake packaging boilerplate)
        string(FIND "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}" "export(TARGETS" _FASTDDS_PYTHON_EXPORT_POS)
        if(NOT _FASTDDS_PYTHON_EXPORT_POS EQUAL -1)
            string(SUBSTRING "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}" 0 ${_FASTDDS_PYTHON_EXPORT_POS} FASTDDS_PYTHON_SWIG_CMAKE_CONTENT)
        endif()
        file(WRITE "${FASTDDS_PYTHON_SWIG_CMAKE_FILE}" "${FASTDDS_PYTHON_SWIG_CMAKE_CONTENT}")

        # SWIG 4.5.0 stopped emitting the Python-2 compatibility aliases its generated
        # header used to carry, and four of Fast-DDS-python's interface files still call
        # PyInt_FromLong through one of them. Under Python 3 that name never meant anything
        # but PyLong_FromLong -- SWIG's own alias defined it as exactly that -- so the call
        # sites are rewritten to the name that survives, which compiles identically under
        # every SWIG version and needs no version pin.
        #
        # Not hypothetical, and not a macOS quirk either: Homebrew moved swig to 4.5.0, and
        # every macOS bindings build started failing to compile the generated wrapper with
        # "use of undeclared identifier 'PyInt_FromLong'". Linux and Windows install a
        # pinned 4.4.x today and so were unaffected, but they inherit the fix the moment
        # their pin moves. A missing file here is a hard CMake error rather than a silent
        # skip, which is what should happen if a version bump moves these interfaces.
        foreach(_fastdds_python_py2_alias_file
                "fastdds/rtps/common/EntityId_t.i"
                "fastdds/rtps/common/GuidPrefix_t.i"
                "fastdds/rtps/common/InstanceHandle.i"
                "fastdds/rtps/common/Locator.i")
            set(_fastdds_python_py2_alias_path
                "${fast_dds_python_SOURCE_DIR}/fastdds_python/src/swig/${_fastdds_python_py2_alias_file}")
            file(READ "${_fastdds_python_py2_alias_path}" _fastdds_python_py2_alias_content)
            # Written only when there is something to change. file(WRITE) is not
            # copy-if-different -- it moves the mtime even for identical bytes -- and these .i
            # files are real SWIG inputs, so rewriting them unconditionally re-ran SWIG and
            # recompiled the whole generated wrapper on EVERY configure of a PYTHON_BINDINGS
            # tree. The set_listener patch below already guards before writing; this is the
            # same guard.
            string(FIND "${_fastdds_python_py2_alias_content}" "PyInt_FromLong"
                _fastdds_python_py2_alias_pos)
            if(NOT _fastdds_python_py2_alias_pos EQUAL -1)
                string(REPLACE "PyInt_FromLong" "PyLong_FromLong"
                    _fastdds_python_py2_alias_content "${_fastdds_python_py2_alias_content}")
                file(WRITE "${_fastdds_python_py2_alias_path}" "${_fastdds_python_py2_alias_content}")
            endif()
        endforeach()

        # Expose DomainParticipant::set_listener's timeout overload to Python.
        #
        # TEMPORARY. The defect is reported to eProsima, and the fix expected from them is to
        # the ROOT CAUSE -- DomainParticipantImpl::set_listener not building an unbounded
        # deadline in the first place. Once a FAST_DDS_VERSION carries that, none of this is
        # needed: not this patch, not python/provizio_dds.py's _detach_participant_listener,
        # and not domain_participant::detach_participant_listener on the C++ side either.
        # All three exist only to keep that unbounded deadline from being reached, and they
        # should be retired together rather than one at a time.
        #
        # How to tell, on a FAST_DDS_VERSION bump: read DomainParticipantImpl::set_listener in
        # the new Fast-DDS. While it still does
        #     auto time_out = time_point<steady_clock>::max();
        #     if (timeout < seconds::max()) { time_out = steady_clock::now() + timeout; }
        # and waits on that, the defect is present and all three pieces stay. A green CI run
        # proves nothing either way: the spin exists only where libstdc++ has to convert a
        # steady_clock deadline (GCC 9 -- the jetson jobs), so every other platform is quiet
        # whether or not the bug is fixed.
        #
        # Separately, on a FAST_DDS_PYTHON_VERSION bump: if upstream ever wraps a timeout
        # overload of its own, inserting ours too would be a redefinition and would fail the
        # wrapper compile. The guard below prevents that by keying on std::chrono::seconds
        # rather than on our own wording, so the patch simply stops applying -- but the
        # duplication is worth checking by hand on any Fast-DDS-python upgrade rather than
        # trusting the guard alone, since it is one string away from the build breaking.
        #
        # Fast-DDS declares four set_listener overloads, two of which take an explicit
        # std::chrono::seconds. Fast-DDS-python %ignores the real method and re-exposes only
        # (listener) and (listener, mask) through %extend, so from Python the ONLY reachable
        # form is the one whose timeout defaults to std::chrono::seconds::max(). That default
        # is not a long wait -- on some standard libraries it is a busy loop:
        #
        #   DomainParticipantImpl::set_listener turns seconds::max() into a deadline of
        #   steady_clock::time_point::max() and waits on it until no listener callback is in
        #   flight. libstdc++ only has a conversion-free wait_until for its own __clock_t,
        #   which is steady_clock ONLY when _GLIBCXX_USE_PTHREAD_COND_CLOCKWAIT is defined
        #   (GCC 10+ with glibc 2.30+). Below that -- Ubuntu 20.04 / GCC 9, which is what the
        #   jetson-20.04 devices and CI runners have -- steady_clock is a FOREIGN clock and
        #   the deadline goes through
        #       system_clock::now() + ceil(deadline - steady_clock::now())
        #   which overflows for a deadline ~292 years out. The underlying wait then returns
        #   immediately, the re-check against the caller's clock says the deadline has not
        #   passed, and the predicate loop goes round again at once. Measured by driving that
        #   same conversion deliberately (a clock libstdc++ must convert, so the arithmetic is
        #   identical on any version): 93 million predicate evaluations in 5 seconds, and the
        #   callback thread it waits for never acquired the mutex in 4.7 of them -- so it does
        #   not merely spin, it withholds the very thing that would end the wait.
        #
        # provizio_dds' C++ side avoids this by passing an explicit finite timeout
        # (domain_participant::detach_participant_listener). Python could not, because no
        # overload taking one was wrapped. This adds the missing one, so the Python
        # participant can detach its listener the same way before delete_participant.
        #
        # Added rather than changing the existing overloads' behaviour: a caller who wants
        # Fast-DDS' documented default still gets it, and the two upstream forms are wrapped
        # byte-for-byte as before. The director INCREF/DECREF bookkeeping is copied exactly
        # from the (listener, mask) form -- it is what keeps the Python listener object alive
        # for as long as C++ holds a pointer to it, and omitting it would trade a hang for a
        # use-after-free.
        set(_fastdds_python_participant_i
            "${fast_dds_python_SOURCE_DIR}/fastdds_python/src/swig/fastdds/dds/domain/DomainParticipant.i")
        file(READ "${_fastdds_python_participant_i}" _fastdds_python_participant_i_content)
        # Anchored on the (listener, mask) signature, which occurs exactly once: the
        # sibling overload takes no mask, and the one added below writes "mask," rather than
        # "mask)" because a third parameter follows it. The obvious anchor -- the doc comment
        # of the next method -- appears twice (create_publisher and its _with_profile twin),
        # and string(REPLACE) would then insert the overload twice and fail the wrapper
        # compile on a redefinition.
        set(_fastdds_python_set_listener_anchor
            [==[    ReturnCode_t set_listener(
            DomainParticipantListener* listener,
            const StatusMask& mask)]==])
        set(_fastdds_python_set_listener_timeout
            [==[    // [provizio_dds] set_listener timeout overload
    /**
     * Modifies the DomainParticipantListener, waiting at most @c timeout_seconds for any
     * listener callback still executing.
     *
     * The overload Python needs: the wrapped forms above leave the timeout at
     * std::chrono::seconds::max(), which busy-loops instead of waiting on standard
     * libraries whose condition_variable has to convert a steady_clock deadline (see the
     * note in provizio_dds' CMakeLists.txt).
     *
     * @param listener new value for the DomainParticipantListener
     * @param mask StatusMask that holds statuses the listener responds to
     * @param timeout_seconds how long to wait for in-flight callbacks, in seconds
     * @return RETCODE_OK, or RETCODE_ERROR if the wait timed out
     */
    ReturnCode_t set_listener(
            DomainParticipantListener* listener,
            const StatusMask& mask,
            unsigned int timeout_seconds)
    {
        eprosima::fastdds::dds::DomainParticipantListener* old_listener =
            const_cast<eprosima::fastdds::dds::DomainParticipantListener*>(self->get_listener());

        eprosima::fastdds::dds::ReturnCode_t ret =
            self->set_listener(listener, mask, std::chrono::seconds(timeout_seconds));

        if ( (eprosima::fastdds::dds::RETCODE_OK == ret) && (listener != old_listener) )
        {

            SWIG_PYTHON_THREAD_BEGIN_BLOCK;
            if (nullptr != listener)
            {
                Swig::Director* director = SWIG_DIRECTOR_CAST(listener);

                if (nullptr != director)
                {
                    Py_INCREF(director->swig_get_self());
                }
            }
            if (nullptr != old_listener)
            {
                Swig::Director* director = SWIG_DIRECTOR_CAST(old_listener);

                if (nullptr != director)
                {
                    Py_DECREF(director->swig_get_self());
                }
            }
            SWIG_PYTHON_THREAD_END_BLOCK;

        }

        return ret;
    }

    ReturnCode_t set_listener(
            DomainParticipantListener* listener,
            const StatusMask& mask)]==])
        # Two DIFFERENT questions, asked separately, because they need opposite answers.
        #
        # "Have WE already patched this file?" is keyed on a marker of our own, so a
        # re-configure is a no-op. Keying that on upstream's std::chrono::seconds instead --
        # as this did -- conflates it with the second question and fails OPEN: any future
        # Fast-DDS-python that merely MENTIONS chrono in DomainParticipant.i, for a doc comment
        # or an unrelated method, silently skips the patch, the build still succeeds, and the
        # three-argument set_listener is simply absent -- which provizio_dds.py swallows in its
        # `except TypeError` fallback, putting the livelock back on every jetson-class host with
        # nothing at all to say it had. That is exactly what the "fail closed" comment below
        # promises will not happen.
        #
        # "Has upstream grown its own timeout overload?" is asked second and is FATAL, not a
        # skip: inserting ours beside theirs fails the wrapper compile on a redefinition, and a
        # fixed dependency turning into a broken build must say so rather than be guessed at.
        set(_fastdds_python_set_listener_marker "// [provizio_dds] set_listener timeout overload")
        string(FIND "${_fastdds_python_participant_i_content}"
            "${_fastdds_python_set_listener_marker}" _fastdds_python_set_listener_marker_pos)
        if(NOT _fastdds_python_set_listener_marker_pos EQUAL -1)
            message(STATUS "Fast-DDS-python: set_listener timeout overload already added -- no-op")
        else()
            string(FIND "${_fastdds_python_participant_i_content}" "std::chrono::seconds"
                _fastdds_python_set_listener_timeout_pos)
            if(NOT _fastdds_python_set_listener_timeout_pos EQUAL -1)
                message(FATAL_ERROR
                    "Fast-DDS-python ${FAST_DDS_PYTHON_VERSION}: DomainParticipant.i already "
                    "mentions std::chrono::seconds, which this project's patch does not account "
                    "for. If upstream now wraps set_listener's timeout overload itself, delete "
                    "this patch; adding ours beside theirs fails the wrapper compile on a "
                    "redefinition. If it is something unrelated, narrow this check.")
            endif()
            string(FIND "${_fastdds_python_participant_i_content}"
                "${_fastdds_python_set_listener_anchor}" _fastdds_python_set_listener_anchor_pos)
            # Fail closed, as the CMakeLists patches above do: a silent no-op here would put
            # the livelock back on every jetson-class host with nothing to say it had.
            if(_fastdds_python_set_listener_anchor_pos EQUAL -1)
                message(FATAL_ERROR
                    "Fast-DDS-python ${FAST_DDS_PYTHON_VERSION}: could not find where to add "
                    "DomainParticipant::set_listener's timeout overload in DomainParticipant.i -- "
                    "upstream text has likely changed. Without it the Python participant cannot "
                    "bound its listener detach, and teardown busy-loops on any standard library "
                    "whose condition_variable converts a steady_clock deadline (Ubuntu 20.04 / GCC 9).")
            endif()
            string(REPLACE
                "${_fastdds_python_set_listener_anchor}"
                "${_fastdds_python_set_listener_timeout}"
                _fastdds_python_participant_i_content "${_fastdds_python_participant_i_content}")
            file(WRITE "${_fastdds_python_participant_i}" "${_fastdds_python_participant_i_content}")
        endif()

        set(FASTDDS_PYTHON_CMAKE_DIR "${fast_dds_python_SOURCE_DIR}/fastdds_python")
        set(FASTDDS_PYTHON_CMAKE_FILE "${FASTDDS_PYTHON_CMAKE_DIR}/CMakeLists.txt")
        set(FASTDDS_PYTHON_MISSING_DEFINITIONS_FIX_HEADER "${CMAKE_CURRENT_BINARY_DIR}/FASTDDS_PYTHON_MISSING_DEFINITIONS_FIX_HEADER.h")
        file(WRITE
            "${FASTDDS_PYTHON_MISSING_DEFINITIONS_FIX_HEADER}"

            "#include \"fastdds/rtps/attributes/ThreadSettings.hpp\"
         using namespace eprosima::fastdds::rtps;"
        )
        file(WRITE
            "${FASTDDS_PYTHON_CMAKE_FILE}"

            "project(fastdds_python VERSION ${FAST_DDS_PYTHON_NUMERIC_VERSION})
        
        # Disable treating warnings as errors in Fast-DDS-python
        if(MSVC)
            add_compile_options(/W0)
        else()
            add_compile_options(-Wno-error -Wno-unused-parameter -Wno-sign-compare -Wno-deprecated-declarations)
        endif()

        # Adds missing ThreadSettings definition
        if(MSVC)
            add_definitions(/FI\"${FASTDDS_PYTHON_MISSING_DEFINITIONS_FIX_HEADER}\")
        else(MSVC)
            # GCC or Clang
            add_definitions(-include \"${FASTDDS_PYTHON_MISSING_DEFINITIONS_FIX_HEADER}\")
        endif(MSVC)
        
        # Disable eProsima auto-linking and enable DLL imports on Windows
        if(WIN32)
            add_definitions(-DEPROSIMA_ALL_DYN_LINK -DEPROSIMA_ALL_NO_LIB)
            # Prevent SWIG from auto-linking python3XX_d.lib in Debug builds
            add_definitions(-DSWIG_PYTHON_INTERPRETER_NO_DEBUG)
        endif()

        add_subdirectory(src/swig)
        "
        )
        file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/.clang-tidy" "${CLANG_TIDY_DISABLE}") # No static analysis in autogenerated code
        add_subdirectory("${FASTDDS_PYTHON_CMAKE_DIR}" "${fast_dds_python_BINARY_DIR}")

        file(GLOB_RECURSE PROVIZIO_DDS_IDL_I_S "${PROVIZIO_DDS_IDLS_SRC_PATTERN}/*.i")
        list(FILTER PROVIZIO_DDS_IDL_I_S EXCLUDE REGEX ".*PubSub.*")

        set(MAIN_I "${CMAKE_CURRENT_BINARY_DIR}/provizio_dds_python_types.i")
        provizio_dds_write_swig_main_i(
            OUTPUT "${MAIN_I}"
            MODULE_NAME provizio_dds_python_types
            IDL_FILES ${PROVIZIO_DDS_IDL_I_S}
            IDLS_ROOT "${PROVIZIO_DDS_IDLS_SRC_DIR}"
            PYTHON3_EXECUTABLE "${Python3_EXECUTABLE}"
        )

        set_source_files_properties(${MAIN_I} PROPERTIES
            CPLUSPLUS ON
            USE_TARGET_INCLUDE_DIRECTORIES TRUE
        )
        swig_add_library(provizio_dds_python_types
            TYPE SHARED
            LANGUAGE python
            SOURCES ${MAIN_I}
        )
        # The module pins the lookup of its own fixed-size array types with specializations of SWIG's
        # inline swig::traits_info<>::type_info() (see cmake/python_bindings/detect_swig_array_templates.py).
        # Fast-DDS-python's module may instantiate the same function for the same C++ type, and macOS's
        # dyld coalesces the weak definitions of inline functions across every loaded image, which would
        # let that one stand in for ours. Hidden inline functions stay each module's own. (Linux loads
        # Python extensions RTLD_LOCAL, and Windows does not coalesce at all.)
        set_target_properties(provizio_dds_python_types PROPERTIES VISIBILITY_INLINES_HIDDEN ON)

        # Add all IDL directories to include directories, as generated files
        # include their headers just as #include "filename.{h,hpp}". Fast-DDS-Gen v4
        # emits .hpp + .ipp alongside (or instead of) the v3 .h flavor, so
        # both header suffixes must be covered here.
        file(GLOB_RECURSE IDLS_SRC_DIRS LIST_DIRECTORIES true "${PROVIZIO_DDS_IDLS_SRC_PATTERN}/*")

        foreach(DIR ${IDLS_SRC_DIRS})
            if(IS_DIRECTORY "${DIR}")
                if(NOT APPLE AND NOT WIN32)
                    target_include_directories(provizio_dds_python_types SYSTEM PRIVATE "${DIR}")
                else(NOT APPLE AND NOT WIN32)
                    # macOS and Windows use case-insensitive file system, so ROS2 Time.h and String.h are confused with system time.h and string.h
                    # So instead of including their directories, we have to include the paths in the generated code
                    provizio_dds_glob_escape(DIR_PATTERN "${DIR}")
                    file(GLOB H_FILES RELATIVE "${DIR}" "${DIR_PATTERN}/*.h")
                    file(GLOB HPP_FILES RELATIVE "${DIR}" "${DIR_PATTERN}/*.hpp")
                    file(GLOB IPP_FILES RELATIVE "${DIR}" "${DIR_PATTERN}/*.ipp")
                    file(GLOB I_FILES RELATIVE "${DIR}" "${DIR_PATTERN}/*.i")
                    file(GLOB CXX_FILES RELATIVE "${DIR}" "${DIR_PATTERN}/*.cxx")

                    set(HEADER_FILES ${H_FILES} ${HPP_FILES} ${IPP_FILES})

                    foreach(GENERATED_FILE ${CXX_FILES} ${HEADER_FILES} ${I_FILES})
                        file(READ "${DIR}/${GENERATED_FILE}" FILE_CONTENT)

                        foreach(HEADER_FILE ${HEADER_FILES})
                            string(REPLACE "#include \"${HEADER_FILE}\"" "#include \"${DIR}/${HEADER_FILE}\"" FILE_CONTENT "${FILE_CONTENT}")
                        endforeach(HEADER_FILE ${HEADER_FILES})

                        file(WRITE "${DIR}/${GENERATED_FILE}" "${FILE_CONTENT}")
                    endforeach(GENERATED_FILE ${CXX_FILES} ${HEADER_FILES} ${I_FILES})
                endif(NOT APPLE AND NOT WIN32)
            endif(IS_DIRECTORY "${DIR}")
        endforeach(DIR ${IDLS_SRC_DIRS})

        if(UNIX AND NOT APPLE AND CMAKE_SIZEOF_VOID_P EQUAL 8)
            set_property(TARGET provizio_dds_python_types PROPERTY SWIG_COMPILE_DEFINITIONS SWIGWORDSIZE64)
        endif(UNIX AND NOT APPLE AND CMAKE_SIZEOF_VOID_P EQUAL 8)

        # We have to disable some of the warnings in the generated code
        if(MSVC)
            target_compile_options(provizio_dds_python_types PRIVATE /W0 /bigobj)
            # Prevent SWIG from auto-linking python3XX_d.lib in Debug builds
            target_compile_definitions(provizio_dds_python_types PRIVATE SWIG_PYTHON_INTERPRETER_NO_DEBUG)
        else()
            target_compile_options(provizio_dds_python_types PRIVATE -Wno-delete-non-virtual-dtor -Wno-unused-parameter -Wno-missing-field-initializers -Wno-deprecated-declarations -Wno-error)
        endif()

        swig_link_libraries(provizio_dds_python_types
            Python3::Module
            provizio_dds_types
            ${FASTDDS_LIB}
            ${FASTCDR_LIB}
            fastdds_python
        )

        # Make sure Fast-DDS is built (and its headers installed) before ANY SWIG code
        # generation runs: the .i preprocessing #includes Fast-DDS/fastcdr headers, so a
        # parallel build that starts SWIG before the libfast_dds ExternalProject has installed
        # them fails non-deterministically with "Unable to find 'fastcdr/config.h'".
        #
        # UseSWIG's target layout varies by CMake version: some versions fold the generation
        # into the <name> target, others split it into a separate <name>_swig_compilation
        # target that runs the generation step. The two SWIG libraries here do NOT necessarily
        # share the same layout — e.g. under CMake 4.x provizio_dds_python_types gets a
        # _swig_compilation target while fastdds_python does not — so we must NOT infer one
        # library's layout from the other's (the previous heuristic probed
        # fastdds_python_swig_compilation to choose a single postfix for both, which left
        # provizio_dds_python_types_swig_compilation ungated under CMake 4.x and raced).
        # Attach the dependency to whichever target spelling actually exists, per library.
        if(FAST_DDS_DEPENDENCIES)
            foreach(_swig_target fastdds_python provizio_dds_python_types)
                foreach(_swig_suffix "" "_swig_compilation")
                    if(TARGET ${_swig_target}${_swig_suffix})
                        add_dependencies(${_swig_target}${_swig_suffix} ${FAST_DDS_DEPENDENCIES})
                    endif()
                endforeach()
            endforeach()
        endif(FAST_DDS_DEPENDENCIES)

        # On Windows, SWIG Python modules are .pyd, not .dll
        if(WIN32)
            set(PYTHON_EXTENSION_SUFFIX ".pyd")
        else()
            set(PYTHON_EXTENSION_SUFFIX "${CMAKE_SHARED_LIBRARY_SUFFIX}")
        endif()

        set(FASTDDS_PYTHON_LIBS
            "${fast_dds_python_BINARY_DIR}/src/swig/fastdds.py"
            "${fast_dds_python_BINARY_DIR}/src/swig/_fastdds_python${PYTHON_EXTENSION_SUFFIX}"
        )
        set(PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS
            "${CMAKE_CURRENT_BINARY_DIR}/provizio_dds_python_types.py"
            "${CMAKE_CURRENT_BINARY_DIR}/_provizio_dds_python_types${PYTHON_EXTENSION_SUFFIX}"
        )
        set(PROVIZIO_DDS_PYTHON_LIBS
            "${CMAKE_CURRENT_SOURCE_DIR}/python/provizio_dds.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/point_cloud2.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/accumulation.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/gps_utils.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/network_recovery.py"
            "${CMAKE_CURRENT_SOURCE_DIR}/python/shm_cleanup.py"
        )
        set(PROVIZIO_DDS_ALL_PYTHON_LIBS
            ${FASTDDS_PYTHON_LIBS}
            ${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS}
            ${PROVIZIO_DDS_PYTHON_LIBS}
        )

        # The libraries of a Fast-DDS built here -- its own, and the OpenSSL runtime placed next to
        # them -- are not listed here: test/python copies them at build time, as that build left
        # them. A list made now would be empty on a first configure, before Fast-DDS is built, and on
        # a later one would hold what an earlier build left there: an OpenSSL the openssl_runtime
        # step then removes, say, whose copy would fail the build.
        if(WIN32)
            # On Windows, Python extension modules (.pyd) need the provizio_dds DLLs at runtime.
            # These are added via generator expressions in test/python/CMakeLists.txt, and the
            # Fast-DDS DLLs with them where Fast-DDS was found rather than built.
            set(PROVIZIO_DDS_PYTHON_EXTRA_DLLS provizio_dds provizio_dds_types)
            if(TARGET fastcdr AND TARGET fastdds)
                list(APPEND PROVIZIO_DDS_PYTHON_EXTRA_DLLS fastcdr fastdds)
            endif()

            # Copy OpenSSL DLLs so they are found before any ABI-incompatible copies
            # (e.g. MinGW-built) that may appear in PATH via os.add_dll_directory().
            # Looked for beside the headers of an OpenSSL found with FindOpenSSL's variables, as a
            # package need not set them -- for a Fast-DDS of the system's only: those a Fast-DDS built
            # here imports are beside it, where its openssl_runtime step places them, and taken from
            # there by test/python and by the install below, as a DLL of the same name beside the
            # headers can be of another configuration, or another build.
            provizio_dds_openssl_include_dir(_OPENSSL_INCLUDE_DIR)
            if(OPENSSL_FOUND AND _OPENSSL_INCLUDE_DIR AND NOT FAST_DDS_INSTALL_DIR)
                get_filename_component(_OPENSSL_ROOT "${_OPENSSL_INCLUDE_DIR}" DIRECTORY)
                provizio_dds_glob_escape(_OPENSSL_ROOT_PATTERN "${_OPENSSL_ROOT}")
                file(GLOB _OPENSSL_DLLS "${_OPENSSL_ROOT_PATTERN}/bin/libssl*.dll" "${_OPENSSL_ROOT_PATTERN}/bin/libcrypto*.dll")
                if(NOT _OPENSSL_DLLS)
                    message(WARNING "OpenSSL DLLs not found under ${_OPENSSL_ROOT}/bin/ (expected libssl*.dll, libcrypto*.dll)")
                endif()
                list(APPEND PROVIZIO_DDS_ALL_PYTHON_LIBS ${_OPENSSL_DLLS})
            endif()
        endif()

        # Find the installation path
        if(PYTHON_PACKAGES_INSTALL_DIR)
            # Installation as Python packages with their __init__.py
            set(FASTDDS_PYTHON_LIBS ${FASTDDS_PYTHON_LIBS} "${CMAKE_CURRENT_SOURCE_DIR}/python/inits/fastdds/__init__.py")
            set(PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS ${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS} "${CMAKE_CURRENT_SOURCE_DIR}/python/inits/provizio_dds_python_types/__init__.py")
            set(PROVIZIO_DDS_PYTHON_LIBS ${PROVIZIO_DDS_PYTHON_LIBS} "${CMAKE_CURRENT_SOURCE_DIR}/python/inits/provizio_dds/__init__.py")

            set(FASTDDS_PYTHON_LIBS_DIR "${PYTHON_PACKAGES_INSTALL_DIR}/fastdds")
            set(PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR "${PYTHON_PACKAGES_INSTALL_DIR}/provizio_dds_python_types")
            set(PROVIZIO_DDS_PYTHON_LIBS_DIR "${PYTHON_PACKAGES_INSTALL_DIR}/provizio_dds")

            # Output the version to the version file, to be used by setup.py
            file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/version.txt" "${PROVIZIO_DDS_VERSION}")
        else(PYTHON_PACKAGES_INSTALL_DIR)
            # Installation as .py files
            execute_process(COMMAND ${Python3_EXECUTABLE} -c "import sysconfig; print(sysconfig.get_path('platlib', vars={'base': '${CMAKE_INSTALL_PREFIX}', 'platbase': '${CMAKE_INSTALL_PREFIX}'}))"
                OUTPUT_VARIABLE _ABS_PYTHON_MODULE_PATH
                OUTPUT_STRIP_TRAILING_WHITESPACE
            )
            get_filename_component(_ABS_PYTHON_MODULE_PATH ${_ABS_PYTHON_MODULE_PATH} ABSOLUTE)
            file(RELATIVE_PATH _REL_PYTHON_MODULE_PATH ${CMAKE_INSTALL_PREFIX} ${_ABS_PYTHON_MODULE_PATH})
            set(FASTDDS_PYTHON_LIBS_DIR ${_REL_PYTHON_MODULE_PATH})
            set(PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR ${_REL_PYTHON_MODULE_PATH})
            set(PROVIZIO_DDS_PYTHON_LIBS_DIR ${_REL_PYTHON_MODULE_PATH})
        endif(PYTHON_PACKAGES_INSTALL_DIR)

        # Install Python artifacts
        install(FILES
            ${FASTDDS_PYTHON_LIBS}
            DESTINATION "${FASTDDS_PYTHON_LIBS_DIR}"
        )
        install(FILES
            ${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS}
            DESTINATION "${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR}"
        )
        install(TARGETS provizio_dds_types
            LIBRARY DESTINATION "${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR}"
            RUNTIME DESTINATION "${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR}"
        )
        install(FILES
            ${PROVIZIO_DDS_PYTHON_LIBS}
            DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
        )

        if(PYTHON_PACKAGES_INSTALL_DIR)
            install(FILES
                "${CMAKE_CURRENT_BINARY_DIR}/version.txt"
                DESTINATION "${PYTHON_PACKAGES_INSTALL_DIR}"
            )
        endif(PYTHON_PACKAGES_INSTALL_DIR)

        if(FAST_DDS_INSTALL_DIR)
            # Local build of Fast-DDS, have to be included with the package then
            install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/lib/" DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
                PATTERN "cmake" EXCLUDE)
            if(WIN32)
                # On Windows, runtime DLLs are in bin/, not lib/
                install(DIRECTORY "${FAST_DDS_INSTALL_DIR}/bin/" DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
                    FILES_MATCHING PATTERN "*.dll")
            endif(WIN32)
        endif(FAST_DDS_INSTALL_DIR)

        # On Windows, Fast-DDS links against OpenSSL for its TLS transport.  Bundle the
        # correct MSVC-built OpenSSL DLLs so they are found before any ABI-incompatible
        # copies (MinGW, MySQL, PHP, etc.) that may exist elsewhere on the system: those beside
        # the headers, for a Fast-DDS of the system's -- a Fast-DDS built here brings those it
        # imports with it, installed above, which a DLL of the same name from there could replace
        if(WIN32 AND OPENSSL_FOUND AND NOT FAST_DDS_INSTALL_DIR)
            # Beside the headers, as above
            provizio_dds_openssl_include_dir(_OPENSSL_INCLUDE_DIR)
            if(_OPENSSL_INCLUDE_DIR)
                get_filename_component(_OPENSSL_ROOT "${_OPENSSL_INCLUDE_DIR}" DIRECTORY)
                install(DIRECTORY "${_OPENSSL_ROOT}/bin/"
                    DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
                    FILES_MATCHING PATTERN "libssl*.dll" PATTERN "libcrypto*.dll")
            endif()
        endif()

        # provizio_dds DLL is needed by the Python extension modules at runtime
        install(TARGETS provizio_dds
            LIBRARY DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
            RUNTIME DESTINATION "${PROVIZIO_DDS_PYTHON_LIBS_DIR}"
        )

        if("${CMAKE_SHARED_LIBRARY_SUFFIX}" STREQUAL ".dylib")
            # Python expects .so and .so only in import
            install(FILES
                "${fast_dds_python_BINARY_DIR}/src/swig/_fastdds_python${CMAKE_SHARED_LIBRARY_SUFFIX}"
                DESTINATION "${FASTDDS_PYTHON_LIBS_DIR}"
                RENAME _fastdds_python.so)
            install(FILES
                "${CMAKE_CURRENT_BINARY_DIR}/_provizio_dds_python_types${CMAKE_SHARED_LIBRARY_SUFFIX}"
                DESTINATION "${PROVIZIO_DDS_PYTHON_TYPES_PYTHON_LIBS_DIR}"
                RENAME _provizio_dds_python_types.so)
        endif("${CMAKE_SHARED_LIBRARY_SUFFIX}" STREQUAL ".dylib")
    endif(PYTHON_BINDINGS)

    if(INSTALL_ONLY_FULLY_QUALIFIED_FAST_DDS_LIBS AND NOT LOOK_FOR_FAST_DDS AND UNIX AND NOT APPLE)
        # Linux: link fastdds libraries by the fully-qualified name (.so.major.minor.patch) as they're incompatible between different .patch versions.
        # In the tree being installed (see _provizio_dds_install_root).
        install(CODE "
            execute_process(COMMAND \"${CMAKE_CURRENT_SOURCE_DIR}/fully_qualified_fastdds_libs.sh\" \"\${_provizio_dds_install_root}/lib\"
                RESULT_VARIABLE _provizio_dds_fully_qualified_result)
            if(NOT _provizio_dds_fully_qualified_result STREQUAL \"0\")
                message(FATAL_ERROR \"fully_qualified_fastdds_libs.sh failed (\${_provizio_dds_fully_qualified_result}): the installed libraries would still link Fast-DDS by a name another Fast-DDS can take.\")
            endif()
        ")
    endif(INSTALL_ONLY_FULLY_QUALIFIED_FAST_DDS_LIBS AND NOT LOOK_FOR_FAST_DDS AND UNIX AND NOT APPLE)

    # Remove cmake config dirs installed by third-party targets.
    # These are not needed at runtime and should not be included in packages or caches.
    # Scoped to specific subdirectories to avoid destroying unrelated cmake configs
    # when installed to a shared prefix.
    # Also remove the pre-3.x `fastrtps` config dir in case this install
    # is layering on top of a prefix that already had a Fast-DDS 1.x/2.x
    # tree there — leaving it behind would let a later
    # `find_package(fastrtps)` pick up the obsolete config from the same
    # prefix.
    # In the tree being installed (see _provizio_dds_install_root): named by the prefix alone, these
    # removed the configuration directories of whatever Fast-DDS the machine staging it had installed.
    install(CODE "
        file(REMOVE_RECURSE \"\${_provizio_dds_install_root}/lib/cmake/fastrtps\")
        file(REMOVE_RECURSE \"\${_provizio_dds_install_root}/lib/cmake/fastdds\")
        file(REMOVE_RECURSE \"\${_provizio_dds_install_root}/lib/cmake/fastcdr\")
        file(REMOVE_RECURSE \"\${_provizio_dds_install_root}/lib/cmake/fastdds_python\")
        file(REMOVE_RECURSE \"\${_provizio_dds_install_root}/lib/cmake/foonathan_memory\")
    ")

    if(ENABLE_TESTS)
        message(STATUS "ENABLE_TESTS is ON: tests will be built and enabled.")
        include(CTest)
        enable_testing()
        add_subdirectory(test)
    endif(ENABLE_TESTS)
endif(HAS_BIN_CACHE)
