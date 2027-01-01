#!/usr/bin/env bash
# Copyright (c) 2026 Magen V Core Contributors
# SPDX-License-Identifier: Apache-2.0
#
# Pinned tool installer for Magen V Core.
# Installs selected tools into <repo>/.tools/.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
TOOLS_DIR="${REPO_ROOT}/.tools"

# Pinned tool versions
VERIBLE_VERSION="v0.0-4318-g18044dc8"
OSS_CAD_TAG="2026-12-07"
OSS_CAD_DATE="20261207"
SAIL_VERSION="0.20.3"
SAIL_RISCV_VERSION="0.17.1"
SAIL_RISCV_SRC_COMMIT="80e9be9c570787cd1bf60e77dedb26cadeb17387"
RISCV_FORMAL_COMMIT="c992aa61fdfe0846c5ed90324c596202a1c69b76"

WANT_LINT=0
WANT_FORMAL=0
WANT_SAIL=0

usage() {
  cat <<EOF
Usage: $(basename "$0") [--lint] [--formal] [--sail] [--all]

Installs pinned verification tools into ${TOOLS_DIR}:
  --lint    Verible ${VERIBLE_VERSION}
  --formal  OSS CAD Suite ${OSS_CAD_TAG} (${OSS_CAD_DATE}), riscv-formal (${RISCV_FORMAL_COMMIT:0:12})
  --sail    Sail ${SAIL_VERSION}, sail-riscv ${SAIL_RISCV_VERSION}, sail-riscv-src (${SAIL_RISCV_SRC_COMMIT:0:12})
  --all     Install all tool groups
EOF
}

if [[ $# -eq 0 ]]; then
  usage
  exit 1
fi

for arg in "$@"; do
  case "${arg}" in
    --lint)   WANT_LINT=1 ;;
    --formal) WANT_FORMAL=1 ;;
    --sail)   WANT_SAIL=1 ;;
    --all)    WANT_LINT=1; WANT_FORMAL=1; WANT_SAIL=1 ;;
    -h|--help) usage; exit 0 ;;
    *)
      echo "ERROR: unknown argument: ${arg}" >&2
      usage >&2
      exit 1
      ;;
  esac
done

detect_arch() {
  local machine
  machine="$(uname -m)"
  case "${machine}" in
    x86_64|amd64)  echo "x86_64" ;;
    aarch64|arm64) echo "aarch64" ;;
    *)
      echo "ERROR: unsupported architecture: ${machine}" >&2
      exit 1
      ;;
  esac
}

ARCH="$(detect_arch)"
mkdir -p "${TOOLS_DIR}"

install_verible() {
  local dst="${TOOLS_DIR}/verible"
  if [[ -x "${dst}/bin/verible-verilog-lint" ]]; then
    if "${dst}/bin/verible-verilog-lint" --version 2>/dev/null | grep -q "${VERIBLE_VERSION}"; then
      echo "[skip] verible ${VERIBLE_VERSION} already installed at ${dst}"
      return 0
    fi
  fi

  local verible_arch="x86_64"
  if [[ "${ARCH}" == "aarch64" ]]; then
    verible_arch="arm64"
  fi
  local tarball="verible-${VERIBLE_VERSION}-linux-static-${verible_arch}.tar.gz"
  local url="https://github.com/chipsalliance/verible/releases/download/${VERIBLE_VERSION}/${tarball}"
  local tmp
  tmp="$(mktemp -d)"

  echo "[install] downloading verible ${VERIBLE_VERSION}..."
  if ! curl -fsSL "${url}" -o "${tmp}/${tarball}"; then
    rm -rf "${tmp}"
    return 1
  fi
  rm -rf "${dst}"
  mkdir -p "${dst}"
  if ! tar -xzf "${tmp}/${tarball}" -C "${dst}" --strip-components=1; then
    rm -rf "${tmp}"
    return 1
  fi
  rm -rf "${tmp}"
  echo "[done] verible ${VERIBLE_VERSION} -> ${dst}"
}

install_oss_cad_suite() {
  local dst="${TOOLS_DIR}/oss-cad-suite"
  local stamp="${dst}/.magen_v_version"
  if [[ -x "${dst}/bin/yosys" && -f "${stamp}" ]] && [[ "$(cat "${stamp}")" == "${OSS_CAD_TAG}" ]]; then
    echo "[skip] oss-cad-suite ${OSS_CAD_TAG} already installed at ${dst}"
    return 0
  fi

  local cad_arch="x64"
  if [[ "${ARCH}" == "aarch64" ]]; then
    cad_arch="arm64"
  fi
  local tarball="oss-cad-suite-linux-${cad_arch}-${OSS_CAD_DATE}.tgz"
  local url="https://github.com/YosysHQ/oss-cad-suite-build/releases/download/${OSS_CAD_TAG}/${tarball}"
  local tmp
  tmp="$(mktemp -d)"

  echo "[install] downloading oss-cad-suite ${OSS_CAD_TAG}..."
  if ! curl -fsSL "${url}" -o "${tmp}/${tarball}"; then
    rm -rf "${tmp}"
    return 1
  fi
  rm -rf "${dst}"
  mkdir -p "${dst}"
  if ! tar -xzf "${tmp}/${tarball}" -C "${dst}" --strip-components=1; then
    rm -rf "${tmp}"
    return 1
  fi
  rm -rf "${tmp}"
  echo "${OSS_CAD_TAG}" > "${stamp}"
  echo "[done] oss-cad-suite ${OSS_CAD_TAG} -> ${dst}"
}

install_git_pinned() {
  local name="$1"
  local url="$2"
  local commit="$3"
  local dst="${TOOLS_DIR}/${name}"

  if [[ -d "${dst}/.git" ]]; then
    local cur
    cur="$(git -C "${dst}" rev-parse HEAD 2>/dev/null || true)"
    if [[ "${cur}" == "${commit}" ]]; then
      echo "[skip] ${name} @ ${commit:0:12} already checked out at ${dst}"
      return 0
    fi
  fi

  echo "[install] fetching ${name} @ ${commit:0:12}..."
  rm -rf "${dst}"
  git init "${dst}" >/dev/null
  git -C "${dst}" remote add origin "${url}"
  git -C "${dst}" fetch --depth 1 origin "${commit}"
  git -C "${dst}" checkout --detach "${commit}" >/dev/null
  echo "[done] ${name} @ ${commit:0:12} -> ${dst}"
}

install_sail_bundle() {
  local dst="${TOOLS_DIR}/sail"
  local stamp="${dst}/.magen_v_sail_version"
  if [[ -x "${dst}/bin/sail" && -f "${stamp}" ]] && [[ "$(cat "${stamp}")" == "${SAIL_VERSION}" ]]; then
    echo "[skip] sail ${SAIL_VERSION} already installed at ${dst}"
  else
    local sail_arch="x86_64"
    if [[ "${ARCH}" == "aarch64" ]]; then
      sail_arch="aarch64"
    fi
    local tarball="sail-linux-${sail_arch}.tar.gz"
    local url="https://github.com/rems-project/sail/releases/download/${SAIL_VERSION}/${tarball}"
    local tmp
    tmp="$(mktemp -d)"

    echo "[install] downloading sail ${SAIL_VERSION}..."
    if ! curl -fsSL "${url}" -o "${tmp}/${tarball}"; then
      rm -rf "${tmp}"
      return 1
    fi
    rm -rf "${dst}"
    mkdir -p "${dst}"
    if ! tar -xzf "${tmp}/${tarball}" -C "${dst}" --strip-components=1; then
      rm -rf "${tmp}"
      return 1
    fi
    rm -rf "${tmp}"
    echo "${SAIL_VERSION}" > "${stamp}"
    echo "[done] sail ${SAIL_VERSION} -> ${dst}"
  fi

  local rdst="${TOOLS_DIR}/sail-riscv"
  local rstamp="${rdst}/.magen_v_sail_riscv_version"
  if [[ -x "${rdst}/bin/sail_riscv_sim" && -f "${rstamp}" ]] && \
     [[ "$(cat "${rstamp}")" == "${SAIL_RISCV_VERSION}" ]]; then
    echo "[skip] sail-riscv ${SAIL_RISCV_VERSION} already installed at ${rdst}"
  else
    local rarch="x86_64"
    if [[ "${ARCH}" == "aarch64" ]]; then
      rarch="aarch64"
    fi
    local rtarball="sail-riscv-Linux-${rarch}.tar.gz"
    local rurl="https://github.com/riscv/sail-riscv/releases/download/${SAIL_RISCV_VERSION}/${rtarball}"
    local rtmp
    rtmp="$(mktemp -d)"

    echo "[install] downloading sail-riscv ${SAIL_RISCV_VERSION}..."
    if ! curl -fsSL "${rurl}" -o "${rtmp}/${rtarball}"; then
      rm -rf "${rtmp}"
      return 1
    fi
    rm -rf "${rdst}"
    mkdir -p "${rdst}"
    if ! tar -xzf "${rtmp}/${rtarball}" -C "${rdst}" --strip-components=1; then
      rm -rf "${rtmp}"
      return 1
    fi
    rm -rf "${rtmp}"
    echo "${SAIL_RISCV_VERSION}" > "${rstamp}"
    echo "[done] sail-riscv ${SAIL_RISCV_VERSION} -> ${rdst}"
  fi

  install_git_pinned \
    "sail-riscv-src" \
    "https://github.com/riscv/sail-riscv.git" \
    "${SAIL_RISCV_SRC_COMMIT}"
}

if [[ "${WANT_LINT}" -eq 1 ]]; then
  install_verible
fi

if [[ "${WANT_FORMAL}" -eq 1 ]]; then
  install_oss_cad_suite
  install_git_pinned \
    "riscv-formal" \
    "https://github.com/YosysHQ/riscv-formal.git" \
    "${RISCV_FORMAL_COMMIT}"
fi

if [[ "${WANT_SAIL}" -eq 1 ]]; then
  install_sail_bundle
fi
