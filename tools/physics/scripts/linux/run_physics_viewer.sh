#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../build/scripts/linux/odin_build.sh"
configuration=development
selection=""
screenshot=""
timing_output=""
build_directory=""
diagnostic_frames=0
timeout_seconds=0
arguments=()
declare -A seen=()
while (($#)); do
  key="$1"
  [[ -z "${seen[$key]:-}" ]] || fail_usage "duplicate option: $key"
  seen[$key]=1
  (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$key requires a value"
  value="$2"
  case "$key" in
    --renderer)
      [[ "$value" == instanced || "$value" == indirect ]] || fail_usage 'renderer must be instanced|indirect' ;;
    --configuration)
      [[ "$value" == development || "$value" == release ]] || fail_usage 'configuration must be development|release'
      configuration="$value" ;;
    --scenario|--recipe|--replay|--results)
      [[ -z "$selection" ]] || fail_usage 'choose only one input selection'
      selection="$key" ;;
    --input)
      [[ "$value" == live || "$value" == scripted ]] || fail_usage 'input must be live|scripted' ;;
    --workers)
      [[ "$value" =~ ^[0-9]{1,2}$ ]] && ((10#$value >= 1 && 10#$value <= 32)) || fail_usage 'workers must be 1..32' ;;
    --compare|--package|--screenshot) ;;
    --timing-output) timing_output="$value" ;;
    --build-directory) build_directory="$value" ;;
    --diagnostic-frames)
      [[ "$value" =~ ^[0-9]{1,5}$ ]] && ((10#$value >= 2 && 10#$value <= 10000)) || fail_usage 'diagnostic-frames must be 2..10000'
      diagnostic_frames=$((10#$value)) ;;
    --frame-pacing)
      [[ "$value" == capped || "$value" == uncapped ]] || fail_usage 'frame-pacing must be capped|uncapped' ;;
    --timeout-seconds)
      [[ "$value" =~ ^[0-9]{1,4}$ ]] && ((10#$value >= 1 && 10#$value <= 3600)) || fail_usage 'timeout-seconds must be 1..3600'
      timeout_seconds=$((10#$value)) ;;
    --frame)
      [[ "$value" =~ ^[0-9]{1,7}$ ]] && ((10#$value <= 1000000)) || fail_usage 'frame must be 0..1000000' ;;
    --memory-mib)
      [[ "$value" =~ ^[0-9]{2,5}$ ]] && ((10#$value >= 64 && 10#$value <= 16384)) || fail_usage 'memory-mib must be 64..16384' ;;
    --window-size)
      [[ "$value" =~ ^([0-9]{3,4}),([0-9]{3,4})$ ]] || fail_usage 'window-size must be WIDTH,HEIGHT'
      ((10#${BASH_REMATCH[1]} >= 640 && 10#${BASH_REMATCH[1]} <= 7680 && 10#${BASH_REMATCH[2]} >= 480 && 10#${BASH_REMATCH[2]} <= 4320)) || fail_usage 'window-size outside bounds' ;;
    *) fail_usage "unknown option: $key" ;;
  esac
  case "$key" in
    --recipe|--replay|--results|--compare|--screenshot|--timing-output)
      [[ "$value" == /* ]] || value="$ROOT/$value"
      if [[ "$key" == --screenshot ]]; then screenshot="$value"; fi ;;
  esac
  [[ "$key" == --configuration || "$key" == --build-directory || "$key" == --timeout-seconds ]] || arguments+=("$key=$value")
  shift 2
done
[[ -z "${seen[--compare]:-}" || "$selection" == --replay ]] || fail_usage 'compare requires replay'
[[ -z "${seen[--package]:-}" || "$selection" == --results ]] || fail_usage 'package requires results'
[[ -z "${seen[--input]:-}" || "$selection" == --scenario && -z "${seen[--diagnostic-frames]:-}${seen[--timing-output]:-}${seen[--frame-pacing]:-}" ]] || fail_usage 'input requires ordinary scenario startup'
[[ -z "${seen[--workers]:-}" || "$selection" == --scenario ]] || fail_usage 'workers requires scenario startup'
[[ -z "${seen[--frame]:-}" || "$selection" == --replay || -n "$screenshot" ]] || fail_usage 'frame requires replay or screenshot'
[[ -z "${seen[--diagnostic-frames]:-}" && -z "${seen[--timing-output]:-}" || -n "${seen[--diagnostic-frames]:-}" && -n "${seen[--timing-output]:-}" ]] || fail_usage 'diagnostic-frames and timing-output are required together'
[[ -z "${seen[--frame-pacing]:-}" || -n "${seen[--diagnostic-frames]:-}" ]] || fail_usage 'frame-pacing requires diagnostics'
[[ -z "${seen[--timeout-seconds]:-}" || -n "${seen[--diagnostic-frames]:-}" || -n "$screenshot" ]] || fail_usage 'timeout requires diagnostics or screenshot'
if ((diagnostic_frames > 0)); then
  [[ -n "$selection" && "$selection" != --results && -z "${seen[--frame]:-}${seen[--compare]:-}${seen[--screenshot]:-}" ]] || fail_usage 'diagnostics require one live/replay selection without seek, comparison or screenshot'
  [[ "$timing_output" == /* ]] || timing_output="$ROOT/$timing_output"
  [[ ! -e "$timing_output" && ! -L "$timing_output" && -d "$(dirname "$timing_output")" ]] || fail_usage 'timing output must be new and parent must exist'
fi
if [[ -z "$build_directory" ]]; then build_directory="$ROOT/build/physics-viewer/linux/$configuration"; fi
[[ "$build_directory" == /* ]] || build_directory="$ROOT/$build_directory"
exe="$build_directory/physics_viewer"
[[ -x "$exe" ]] || fail_usage "build viewer first: $exe"
if [[ -n "$screenshot" ]]; then
  [[ ! -e "$screenshot" && ! -L "$screenshot" ]] || fail_usage 'screenshot exists'
  [[ -d "$(dirname "$screenshot")" ]] || fail_usage 'screenshot parent must exist'
  cd "$ROOT"
  if ((timeout_seconds == 0)); then timeout_seconds=60; fi
  exec timeout --foreground --kill-after=5 "$timeout_seconds" "$exe" "${arguments[@]}"
fi
cd "$ROOT"
if ((diagnostic_frames > 0)); then
  if ((timeout_seconds == 0)); then timeout_seconds=$(((diagnostic_frames + 59) / 60 + 30)); fi
  exec timeout --foreground --kill-after=5 "$timeout_seconds" "$exe" "${arguments[@]}"
fi
exec "$exe" "${arguments[@]}"
