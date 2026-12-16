#!/bin/bash

# Copyright 2023 Provizio Ltd.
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

# Use as:
# install_dependencies.sh [PYTHON=OFF|ON] [STATIC_ANALYSIS=OFF|ON] [INSTALL_ROS=OFF|ON] [FAST_DDS_INSTALL=OFF|ON|install_path]
# (Ubuntu 20.04+ or macOS X required)

set -e

PYTHON=${1:-"OFF"}
STATIC_ANALYSIS=${2:-"OFF"}
INSTALL_ROS=${3:-"OFF"}
FAST_DDS_INSTALL=${4:-"OFF"}
CC=${CC:-"gcc"}

FAST_DDS_VERSION=${FAST_DDS_VERSION:-v3.6.2.0}
FAST_CDR_VERSION=${FAST_CDR_VERSION:-v2.3.5}
# The same tag the CMake build pins (FOONATHAN_MEMORY_VENDOR_VERSION in CMakeLists.txt), so a
# system-wide install and a from-source build ship one foonathan_memory.
FOONATHAN_MEMORY_VENDOR_VERSION=${FOONATHAN_MEMORY_VENDOR_VERSION:-v1.4.1}
SWIG_VERSION=${SWIG_VERSION:-4.4.1}

if [[ "${OSTYPE}" == "darwin"* ]]; then
  # macOS

  if [[ "${INSTALL_ROS}" != "OFF" ]]; then
    echo "INSTALL_ROS installation option is not supported in macOS yet"
    exit 1
  fi

  if [[ "${FAST_DDS_INSTALL}" != "OFF" ]]; then
    echo "FAST_DDS_INSTALL option is not supported in macOS yet"
    exit 1
  fi

  # No compiler is installed here. Both gcc and clang are Apple's clang in macOS, out of the Command
  # Line Tools, which Homebrew itself requires. Homebrew's GCC goes by other names (gcc-16) and its
  # LLVM stays off the search path, so neither would be used -- while on Intel Macs, which Homebrew
  # no longer prebuilds its packages for, it would spend hours compiling them.

  # Likewise, leave a package that is installed already as it is, rather than have "brew install"
  # upgrade it, which may mean compiling it.
  export HOMEBREW_NO_INSTALL_UPGRADE=1

  # Install CMake and Ninja
  brew install cmake || echo "Skipping, as it's likely already installed"
  brew install ninja || echo "Skipping, as it's likely already installed"

  # Install Eigen3 (optional provizio_dds dependency: accelerates point clouds accumulation linear algebra)
  brew install eigen || echo "Skipping, as it's likely already installed"

  # Install openssl
  brew install openssl || echo "Skipping, as it's likely already installed"

  if [[ "${PYTHON}" != "OFF" ]]; then
    # Install Python and related dependencies, unless Homebrew has installed any Python 3 already:
    # "brew install python3" would add its newest one beside it, which may mean compiling it and
    # upgrading what it depends on, CMake included, only for python3 to go on naming the other
    if ! brew list --formula 2>/dev/null | grep -q "^python@3\."; then
      brew install python3 || echo "Skipping, as it's likely already installed"
    fi

    # Install SWIG and its dependencies, if not yet installed
    brew install swig || echo "Skipping, as it's likely already installed"

    # Make a virtual environment to avoid "error: externally-managed-environment"
    python3 -m venv /tmp/provizio_dds.venv
    # shellcheck source=/dev/null
    source /tmp/provizio_dds.venv/bin/activate
    python3 -m pip install wheel setuptools "numpy>=1.16" "transforms3d>=0.4.1"
    deactivate
  fi

  if [[ "${STATIC_ANALYSIS}" != "OFF" ]]; then
    # Install LLVM, for its clang-format and clang-tidy: Apple's Command Line Tools have neither
    brew install llvm || echo "Skipping, as it's likely already installed"

    # Install cppcheck
    brew install cppcheck || echo "Skipping, as it's likely already installed"

    # Put clang-format and clang-tidy on the search path
    ln -s "$(brew --prefix llvm)/bin/clang-format" "/usr/local/bin/clang-format"
    ln -s "$(brew --prefix llvm)/bin/clang-tidy" "/usr/local/bin/clang-tidy"
  fi
else
  # Linux (Ubuntu 20.04+ assumed)

  if [[ "${EUID}" != "0" ]]; then
    echo "Root permissions required"
    exit 1
  fi

  # Ubuntu 18.04 is no longer supported. Said first, from /etc/os-release, ahead of any apt call:
  # one failing on an archive no longer served would otherwise be all that is reported.
  # shellcheck source=/dev/null
  if [ -r /etc/os-release ] && [ "$(. /etc/os-release && echo "${ID:-}:${VERSION_ID:-}")" = "ubuntu:18.04" ]; then
    echo "Ubuntu 18.04 is no longer supported by provizio_dds: Ubuntu 20.04 or newer is required." >&2
    exit 1
  fi

  # Everything this script downloads and builds, as root, goes in here rather than under a fixed
  # name in /tmp: any user of the machine can create /tmp/<name> first, as a file whose contents a
  # build then runs (a GNUmakefile a make would read ahead of the Makefile) or as a link a download
  # would write through, and on the self-hosted CI runners the machine outlives the job. mktemp's
  # directory is the invoking user's own, 0700.
  WORK_DIR="$(mktemp -d)"
  trap 'rm -rf "${WORK_DIR}"' EXIT

  # apt on CI hosts fails transiently far more often than it fails meaningfully: a mirror
  # returning 5xx or closing a connection mid-download, a stale package list after a mirror
  # rotation, and — on GitHub-hosted runners — unattended-upgrades holding the dpkg lock for the
  # first minute or two of the job. Every one of those aborts an otherwise healthy build, and
  # this script is re-run from scratch inside the congested-network Docker image on every CI
  # run, so it is the single largest apt surface in the project.
  #
  # Two layers of defence, because they cover different failures:
  #   - Acquire::Retries makes apt itself retry an individual failed download.
  #   - DPkg::Lock::Timeout waits for the dpkg lock instead of failing instantly.
  #   - The outer loop covers what neither does: a refreshed package list between attempts,
  #     with exponential backoff, for the "404 on a package version" case after a rotation.
  APT_MAX_ATTEMPTS=${APT_MAX_ATTEMPTS:-5}
  APT_OPTIONS=(-o "Acquire::Retries=3" -o "DPkg::Lock::Timeout=180")

  # apt_get <args...>: run apt-get with those options, retrying transient failures.
  apt_get() {
    local attempt=1
    local delay=5
    while true; do
      if apt-get "${APT_OPTIONS[@]}" "$@"; then
        return 0
      fi
      if [[ "${attempt}" -ge "${APT_MAX_ATTEMPTS}" ]]; then
        echo "apt-get $* failed after ${APT_MAX_ATTEMPTS} attempts" >&2
        return 1
      fi
      echo "apt-get $* failed (attempt ${attempt}/${APT_MAX_ATTEMPTS}); retrying in ${delay}s..." >&2
      sleep "${delay}"
      delay=$((delay * 2))
      # A stale package list is a common cause; refresh it before trying again. Its own
      # failure is not fatal here — the retry of the real command is what matters.
      apt-get "${APT_OPTIONS[@]}" update || true
      attempt=$((attempt + 1))
    done
  }

  # apt_get_optional <args...>: same options but NO retries, for calls whose failure is an
  # expected outcome the caller handles (e.g. a held package) rather than a transient fault.
  apt_get_optional() {
    apt-get "${APT_OPTIONS[@]}" "$@"
  }

  # Downloads fail transiently for the same reasons apt does — a 503 from GitHub or a mirror,
  # a connection reset mid-stream, a DNS blip — and every one of them aborted the job. Observed:
  # "HTTP request sent, awaiting response... 503 Service Unavailable" fetching the SWIG tarball,
  # which then fed a truncated stream straight into tar ("gzip: stdin: unexpected end of file").
  #
  # wget does NOT retry HTTP 5xx by default, hence --retry-on-http-error; the outer loop covers
  # what its own retries do not (a stream that dies mid-transfer, a name-resolution failure).
  # Everything lands in a FILE first and is only then unpacked, so a truncated download can
  # never be piped into tar as if it were complete. All options predate Ubuntu 20.04's wget 1.20.
  DOWNLOAD_MAX_ATTEMPTS=${DOWNLOAD_MAX_ATTEMPTS:-5}

  # download <url> <output-path>
  download() {
    local url="$1"
    local output="$2"
    local attempt=1
    local delay=5
    while true; do
      if wget --tries=3 --timeout=30 --waitretry=10 \
              --retry-on-http-error=408,429,500,502,503,504 \
              -O "${output}" "${url}"; then
        return 0
      fi
      rm -f "${output}"  # A partial file must never be mistaken for a complete one.
      if [[ "${attempt}" -ge "${DOWNLOAD_MAX_ATTEMPTS}" ]]; then
        echo "Failed to download ${url} after ${DOWNLOAD_MAX_ATTEMPTS} attempts" >&2
        return 1
      fi
      echo "Download of ${url} failed (attempt ${attempt}/${DOWNLOAD_MAX_ATTEMPTS}); retrying in ${delay}s..." >&2
      sleep "${delay}"
      delay=$((delay * 2))
      attempt=$((attempt + 1))
    done
  }

  # Update apt cache
  apt_get update

  # Install lsb-release for checking Ubuntu version and accessing https
  apt_get install -y --no-install-recommends lsb-release ca-certificates

  # Install build-essential
  apt_get install -y --no-install-recommends build-essential

  # Install patchelf
  apt_get install -y --no-install-recommends patchelf

  # Install unzip
  apt_get install -y --no-install-recommends unzip

  # Install Eigen3 (optional provizio_dds dependency: accelerates point clouds accumulation linear algebra)
  apt_get install -y --no-install-recommends libeigen3-dev

  # Check if running in Ubuntu 20
  UBUNTU_20=false
  if lsb_release -a | grep -q 20; then
    echo "Running in Ubuntu 20 detected..."
    UBUNTU_20=true
  fi

  # Check if running in Ubuntu 22
  UBUNTU_22=false
  if lsb_release -a | grep -q 22; then
    echo "Running in Ubuntu 22 detected..."
    UBUNTU_22=true
  fi

  # Install GCC/clang
  if [[ "${CC}" == "gcc" ]]; then
    apt_get install -y --no-install-recommends gcc g++
  else
    apt_get install -y --no-install-recommends clang
  fi

  # Install make
  apt_get install -y --no-install-recommends make ninja-build

  # Install CMake
  if [ "${UBUNTU_20}" = true ]; then
      CMAKE_VERSION=3.25.2-0kitware1ubuntu20.04.1
      apt_get install -y software-properties-common lsb-release wget
      download https://apt.kitware.com/keys/kitware-archive-latest.asc "${WORK_DIR}/kitware-archive-latest.asc"
      gpg --dearmor - < "${WORK_DIR}/kitware-archive-latest.asc" | tee /etc/apt/trusted.gpg.d/kitware.gpg >/dev/null
      rm -f "${WORK_DIR}/kitware-archive-latest.asc"
      apt-add-repository "deb https://apt.kitware.com/ubuntu/ $(lsb_release -cs) main"
      apt_get update
      apt_get install -y --no-install-recommends kitware-archive-keyring
      apt_get_optional install -y --no-install-recommends --allow-downgrades cmake=${CMAKE_VERSION} cmake-data=${CMAKE_VERSION} || echo "Skipping installing cmake, it's likely already installed and held"
  else
      apt_get install -y --no-install-recommends cmake
  fi

  # Install git
  apt_get install -y --no-install-recommends git

  # Install libssl-dev
  apt_get install -y --no-install-recommends libssl-dev

  if [[ "${STATIC_ANALYSIS}" != "OFF" ]]; then
    # Install cppcheck, clang-format and clang-tidy (and clang for proper clang-tidy checks)
    apt_get install -y --no-install-recommends clang clang-format clang-tidy cppcheck
  fi

  if [[ "${FAST_DDS_INSTALL}" != "OFF" ]]; then
    # Install Fast-DDS instead of building it with provizio_dds, if enabled
    (
      if [[ "${FAST_DDS_INSTALL}" == "ON" ]]; then
        FAST_DDS_INSTALL="/usr/local/"
      fi

      apt_get install -y --no-install-recommends wget python3-pip libasio-dev libtinyxml2-dev
      mkdir "${WORK_DIR}/fastdds"

      # Foonathan memory
      # --depth 1 throughout this block: none of these builds reads its git history, and the
      # transfer is where a clone breaks — a stalled connection or a DNS failure partway
      # through a large pack fails the whole install. The refs below are tags, which is what
      # --branch needs; a raw SHA would need the depth dropped with it.
      cd "${WORK_DIR}/fastdds"
      git clone --depth 1 --branch "${FOONATHAN_MEMORY_VENDOR_VERSION}" https://github.com/eProsima/foonathan_memory_vendor.git
      mkdir foonathan_memory_vendor/build
      cd foonathan_memory_vendor/build
      cmake .. -G Ninja -DCMAKE_INSTALL_PREFIX="${FAST_DDS_INSTALL}" -DBUILD_SHARED_LIBS=ON
      cmake --build . --target install

      # Fast CDR
      cd "${WORK_DIR}/fastdds"
      git clone --depth 1 --branch "${FAST_CDR_VERSION}" https://github.com/eProsima/Fast-CDR.git
      cd Fast-CDR
      mkdir build
      cd build
      cmake .. -G Ninja -DCMAKE_INSTALL_PREFIX="${FAST_DDS_INSTALL}" -DBUILD_SHARED_LIBS=ON
      cmake --build . --target install

      # Fast DDS
      cd "${WORK_DIR}/fastdds"
      git clone --depth 1 --branch "${FAST_DDS_VERSION}" https://github.com/eProsima/Fast-DDS.git
      cd Fast-DDS
      mkdir build
      cd build
      cmake .. -G Ninja -DCMAKE_INSTALL_PREFIX="${FAST_DDS_INSTALL}" -DBUILD_SHARED_LIBS=ON
      cmake --build . --target install
    )
  fi

  if [[ "${INSTALL_ROS}" != "OFF" ]]; then
    # Install ROS2 Dependencies and configure appropriately

    if [[ "${ROS2_VERSION:-}" == "" ]]; then
      if [ "${UBUNTU_20}" = true ]; then
        ROS2_VERSION="galactic"
      elif [ "${UBUNTU_22}" = true ]; then
        ROS2_VERSION="humble"
      else
        ROS2_VERSION="jazzy"
      fi
    fi

    echo "Installing ROS2: ${ROS2_VERSION}..."

    apt_get install  -y --no-install-recommends locales
    locale-gen en_US en_US.UTF-8
    update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
    export LANG=en_US.UTF-8
    apt_get install -y --no-install-recommends software-properties-common
    add-apt-repository universe
    apt_get install -y --no-install-recommends curl
    # curl's --retry already covers transient HTTP errors (408, 429, 5xx) as well as connection
    # failures, so it needs no outer loop of its own.
    curl -sSL --retry 5 --retry-delay 5 --retry-connrefused \
         https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
         -o /usr/share/keyrings/ros-archive-keyring.gpg
    # shellcheck source=/dev/null
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(. /etc/os-release && echo "$UBUNTU_CODENAME") main" | tee /etc/apt/sources.list.d/ros2.list > /dev/null
    apt_get update
    apt_get install -y --no-install-recommends "ros-${ROS2_VERSION}-desktop"
  fi

  if [[ "${PYTHON}" != "OFF" ]]; then
    # Install Python and related dependencies
    apt_get install -y --no-install-recommends python3 python3-pip python3-venv libpython3-dev python3-setuptools

    # Install SWIG >= 4.4 from source (apt versions are too old or broken across Ubuntu releases)
    CURRENT_SWIG_VERSION=$(swig -version 2>/dev/null | grep -oP 'SWIG Version \K[0-9.]+' || echo "0.0.0")
    if [ "$(printf '%s\n' "4.4.0" "${CURRENT_SWIG_VERSION}" | sort -V | head -n1)" != "4.4.0" ]; then
      echo "Installing SWIG v${SWIG_VERSION} from source (current: ${CURRENT_SWIG_VERSION})..."
      (
        set -eu

        apt_get install -y --no-install-recommends wget libpcre2-dev automake bison byacc
        cd "${WORK_DIR}"
        download "https://github.com/swig/swig/archive/refs/tags/v${SWIG_VERSION}.tar.gz" "swig-${SWIG_VERSION}.tar.gz"
        tar --no-same-owner -xzf "swig-${SWIG_VERSION}.tar.gz"
        rm -f "swig-${SWIG_VERSION}.tar.gz"
        cd "swig-${SWIG_VERSION}"
        ./autogen.sh
        ./configure
        make -j8
        make install
      )
      # The distribution's SWIG goes once this one is in place, not before, so that a failed build
      # leaves the machine the SWIG it had. On Ubuntu up to 22.04 the swig package holds little but
      # links to swig<N>.0, which holds the program and stays when swig alone is removed, where
      # CMake's own SWIG lookup could come across it first. Each on its own, as apt removes nothing
      # when one of several names is no package it knows (24.04 has no swig4.0).
      for SWIG_PACKAGE in swig swig4.0 swig3.0; do
        apt_get_optional remove -y "${SWIG_PACKAGE}" 2>/dev/null || true
      done
    else
      echo "SWIG ${CURRENT_SWIG_VERSION} already installed, skipping..."
    fi

    # Install specific Cython in older versions of Python (see https://github.com/numpy/numpy/issues/24377)
    python_version=$(python3 -c 'import sys; print("".join(map(str, sys.version_info[:2])))')
    if [[ "${python_version}" -lt "39" ]]; then
        python3 -m pip install "Cython<3"
    fi

    # Install Python runtime dependencies
    python3 -m pip install "numpy>=1.16" "transforms3d>=0.4.1" --break-system-packages || python3 -m pip install "numpy>=1.16" "transforms3d>=0.4.1"
  fi

  # patchelf 0.18, which the prebuilt binaries are rewritten with (the --replace-needed of
  # fully_qualified_fastdds_libs.sh, the --set-rpath of build_cache.sh), where the distribution's is
  # older: Ubuntu 20.04's 0.10 predates many fixes to how it rewrites a binary (0.9 broke binaries on
  # --replace-needed), and the aarch64 binaries are built on 20.04. Skipped where 0.18 or newer is
  # found already, as on the persistent self-hosted runners after their first job, which run this
  # script at every job's start. Nothing else needs it, so a download that fails -- GitHub out of a
  # firewalled network's reach, say -- only warns; build_cache.sh is where an old one is refused.
  # The release asset is checked against its digest before anything of it runs, as root; GitHub
  # states none for it, so this one was taken from two separate downloads that agreed. Unpacked as
  # root's own rather than as the tarball's owner (uid 1000), and installed into /usr/local, ahead of
  # /usr on PATH, rather than over the file the distribution's patchelf package owns.
  PATCHELF_VERSION="0.18.0"
  PATCHELF_SHA256="64de10e4c6b8b8379db7e87f58030f336ea747c0515f381132e810dbf84a86e7"
  PATCHELF_FOUND="$(patchelf --version 2>/dev/null | awk '{print $2}')"
  if [ "${UBUNTU_20}" = true ] && [ "$(printf '%s\n' "${PATCHELF_VERSION}" "${PATCHELF_FOUND:-0}" | sort -V | head -n1)" != "${PATCHELF_VERSION}" ]; then
    if download "https://github.com/NixOS/patchelf/releases/download/${PATCHELF_VERSION}/patchelf-${PATCHELF_VERSION}.tar.gz" "${WORK_DIR}/patchelf-${PATCHELF_VERSION}.tar.gz"; then
      (
        set -eu
        cd "${WORK_DIR}"
        echo "${PATCHELF_SHA256}  patchelf-${PATCHELF_VERSION}.tar.gz" | sha256sum -c -
        tar --no-same-owner -xzf "patchelf-${PATCHELF_VERSION}.tar.gz"
        cd "patchelf-${PATCHELF_VERSION}"
        ./configure --prefix=/usr/local
        make
        make install
      )
      hash -r
      if [ "$(patchelf --version 2>/dev/null)" != "patchelf ${PATCHELF_VERSION}" ]; then
        echo "patchelf ${PATCHELF_VERSION} was installed into /usr/local/bin, but PATH finds $(command -v patchelf) first" >&2
        exit 1
      fi
    else
      echo "Warning: could not download patchelf ${PATCHELF_VERSION}; keeping patchelf ${PATCHELF_FOUND:-(none)}, older than that" >&2
    fi
  fi
fi

echo "Done installing provizio_dds build dependencies!"
