#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
ODIN_TARGET="linux_amd64"
ODIN_MICROARCH="x86-64-v3"


fail_usage() {
  printf 'error: %s\n' "$*" >&2
  exit 2
}

detect_available_worker_count() {
  local detected=1
  if command -v nproc >/dev/null 2>&1; then
    detected="$(nproc)"
  elif command -v getconf >/dev/null 2>&1; then
    detected="$(getconf _NPROCESSORS_ONLN 2>/dev/null || printf '1')"
  fi
  if ! [[ "$detected" =~ ^[1-9][0-9]*$ ]]; then detected=1; fi
  if ((detected > 64)); then detected=64; fi
  printf '%s\n' "$detected"
}

AVAILABLE_WORKER_COUNT="$(detect_available_worker_count)"
ODIN_THREAD_COUNT="$AVAILABLE_WORKER_COUNT"
if ((ODIN_THREAD_COUNT > 8)); then ODIN_THREAD_COUNT=8; fi

require_odin() {
  source "$ROOT/tools/toolchains/scripts/linux/toolchain_common.sh"
  toolchain_odin "$1"
}

safe_name() {
  printf '%s' "$1" | tr '/\\' '__'
}

set_odin_profile() {
  local configuration="$1"
  local -n profile_arguments="$2"
  case "$configuration" in
    development)
      profile_arguments=(-debug -o:none -source-code-locations:normal)
      ;;
    release)
      profile_arguments=(-o:speed -no-bounds-check -disable-assert -source-code-locations:none)
      ;;
    *) fail_usage "unknown build configuration: $configuration" ;;
  esac
}

configure_odin_profile() {
  local artifact_group="$1"
  local package="$2"
  local configuration="$3"
  local precision="${4:-float32}"
  local math_checks="${5:-off}"
  local output_dir="$ROOT/build/$artifact_group/$configuration"
  if [[ "$precision" == mixed64 ]]; then output_dir+="/mixed64"; fi
  if [[ "$math_checks" == on ]]; then output_dir+="/math-checks"; fi
  mkdir -p "$output_dir"
  ODIN_PROFILE_OUTPUT="$output_dir/$(safe_name "$package")"
  rm -f "$ODIN_PROFILE_OUTPUT" "$ODIN_PROFILE_OUTPUT.o"
  set_odin_profile "$configuration" ODIN_PROFILE_ARGUMENTS
  printf 'BUILD_PROFILE package=%s configuration=%s executable=%s symbols=embedded\n' \
    "$package" "$configuration" "$ODIN_PROFILE_OUTPUT"
}
