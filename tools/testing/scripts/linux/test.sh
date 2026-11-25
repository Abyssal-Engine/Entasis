#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../build/scripts/linux/odin_build.sh"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/test_support.sh"

odin=""
odin_count=0
scope=""
scope_count=0
configuration=""
configuration_count=0
tests=""
tests_count=0
threads=""
threads_count=0
destruction_api="session"
precision="float32"
math_checks="off"
precision_candidate=""
timeout_seconds=""
declare -A precision_seen=()
while (($# > 0)); do
  case "$1" in
    --precision|--math-checks|--precision-candidate|--timeout-seconds|--destruction-api)
      [[ -z "${precision_seen[$1]:-}" ]] || fail_usage "$1 may be supplied only once"
      precision_seen[$1]=1
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$1 requires a value"
      case "$1" in
        --destruction-api) destruction_api="$2" ;;
        --precision) precision="$2" ;;
        --math-checks) math_checks="$2" ;;
        --precision-candidate) precision_candidate="$2" ;;
        --timeout-seconds) timeout_seconds="$2" ;;
      esac
      shift 2
      ;;

    --odin)
      ((odin_count += 1))
      ((odin_count <= 1)) || fail_usage "--odin may be supplied only once"
      (($# >= 2)) || fail_usage "--odin requires a value"
      odin="$2"
      shift 2
      ;;
    --scope)
      ((scope_count += 1))
      ((scope_count <= 1)) || fail_usage "--scope may be supplied only once"
      (($# >= 2)) || fail_usage "--scope requires a value"
      scope="$2"
      shift 2
      ;;
    --configuration)
      ((configuration_count += 1))
      ((configuration_count <= 1)) || fail_usage "--configuration may be supplied only once"
      (($# >= 2)) || fail_usage "--configuration requires a value"
      configuration="$2"
      shift 2
      ;;
    --tests)
      ((tests_count += 1))
      ((tests_count <= 1)) || fail_usage "--tests may be supplied only once"
      (($# >= 2)) || fail_usage "--tests requires a value"
      tests="$2"
      shift 2
      ;;
    --threads)
      ((threads_count += 1))
      ((threads_count <= 1)) || fail_usage "--threads may be supplied only once"
      (($# >= 2)) || fail_usage "--threads requires a value"
      threads="$2"
      shift 2
      ;;
    *) fail_usage "unknown option: $1" ;;
  esac
done
if ((odin_count > 0)); then [[ -n "$odin" ]] || fail_usage "--odin requires a non-empty value"; fi
[[ -n "$scope" ]] || fail_usage "missing required --scope <scope>"
package="$(test_scope_to_package "$scope")" || fail_usage "unknown test scope: $scope"
if ((configuration_count == 0)); then configuration="development"; fi
case "$configuration" in
  development|release) ;;
  "") fail_usage "--configuration requires a non-empty value" ;;
  *) fail_usage "unknown configuration: $configuration" ;;
esac
if ((tests_count > 0)); then
  validate_test_selector_list "$tests" || fail_usage "invalid test selector list: $tests"
fi
if ((threads_count == 0)); then
  threads="$ODIN_TEST_THREADS"
else
  validate_test_thread_count "$threads" || fail_usage "invalid test thread count: $threads"
fi
case "$precision" in float32|mixed64) ;; *) fail_usage "--precision must be float32 or mixed64" ;; esac
if [[ ( "$scope" == benchmark-stage-work || "$scope" == benchmark-fixed-work ) && "$precision" == mixed64 ]]; then fail_usage "new benchmark scopes require float32"; fi
case "$math_checks" in off|on) ;; *) fail_usage "--math-checks must be off or on" ;; esac
if [[ "$scope" == benchmark-precision ]]; then
  case "$precision_candidate" in
    baseline|origin) candidate_precision="float32" ;;
    mixed64) candidate_precision="mixed64" ;;
    *) fail_usage "benchmark-precision requires --precision-candidate baseline|origin|mixed64" ;;
  esac
  [[ -z "${precision_seen[--precision]:-}" || "$precision" == "$candidate_precision" ]] || fail_usage "conflicting precision and candidate"
  precision="$candidate_precision"
elif [[ -n "${precision_seen[--precision-candidate]:-}" ]]; then
  fail_usage "--precision-candidate is only valid for benchmark-precision"
fi
if [[ "$scope" == precision-* && "$precision" != mixed64 ]]; then fail_usage "precision scopes require mixed64"; fi
if [[ -n "$timeout_seconds" ]]; then
  [[ "$timeout_seconds" =~ ^[1-9][0-9]{0,3}$ ]] && ((10#$timeout_seconds <= 3600)) || fail_usage "--timeout-seconds must be 1..3600"
fi
[[ "$destruction_api" == lowlevel || "$destruction_api" == session ]] || fail_usage "--destruction-api requires lowlevel|session"
[[ -z "${precision_seen[--destruction-api]:-}" || "$scope" == destruction-benchmark && "$precision" == float32 ]] || fail_usage "--destruction-api requires destruction-benchmark and float32"
require_odin "$odin"
test_display="${tests:-all}"
printf 'TEST_CONFIG scope=%s tests=%s threads=%s\n' "$scope" "$test_display" "$threads"
run_test_package "$package" "$configuration" "$tests" "$threads" "$precision" "$math_checks" "$precision_candidate" "$timeout_seconds" "$destruction_api"
printf 'TEST_OK scope=%s\n' "$scope"
