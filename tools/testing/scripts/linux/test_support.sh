#!/usr/bin/env bash
ODIN_TEST_THREADS="$AVAILABLE_WORKER_COUNT"
TEST_PACKAGES=(
  root
  benchmark_support
  benchmark_abi_overhead
  benchmark_query
  benchmark_spatial_query
  benchmark_report
  benchmark_world_lifecycle
  physics_visuals
  cooking
  destruction
  destruction_boundary
  destruction_physical_boundary
  fracture_jobs_boundary
  fracture_activation_boundary
  bodies
  broadphase
  collections
  collision_batching
  collision_pairs
  contact_optimization
  constraints
  intrinsics
  islands
  layout
  narrowphase_integration
  queries
  public_api
  release_parity
  shapes
  simulation
  solver_kernels
  sweeps
  tasking_multi
  tasking_single
  threading
  trees
  utilities_bundles
  utilities_math
  utilities_memory
)
CODEGEN_PACKAGES=(
  bodies/codegen
  simulation/codegen
  solver_kernels/codegen
)


test_scope_to_package() {
  case "$1" in
    destruction-benchmark) printf '%s\n' destruction_benchmark ;;
    convex-shards) printf '%s\n' convex_shards ;;
    destruction|destruction-boundary|destruction-physical-boundary|fracture-jobs-boundary|fracture-activation-boundary) printf '%s\n' "${1//-/_}" ;;
    benchmark-solver-contacts) printf '%s\n' solver_contacts ;;
    benchmark-stage-work) printf '%s\n' simulation_stage_work ;;
    benchmark-fixed-work) printf '%s\n' solver_fixed_work ;;
    benchmark-world-lifecycle) printf '%s\n' benchmark_world_lifecycle ;;
    precision-bounds|precision-broadphase|precision-storage|precision-collisions|precision-constraints|precision-targets|precision-mutations|precision-callbacks|precision-queries|precision-snapshots|benchmark-precision|root|scene-stability|benchmark-support|benchmark-report|benchmark-abi-overhead|benchmark-quality|benchmark-query|benchmark-spatial-query|physics-visuals|physics-viewer|cooking|bodies|broadphase|collections|collision-batching|collision-pairs|contact-optimization|constraints|intrinsics|islands|layout|narrowphase-integration|queries|public-api|release-parity|shapes|simulation|solver-kernels|sweeps|tasking-multi|tasking-single|threading|trees|utilities-bundles|utilities-math|utilities-memory)
      printf '%s\n' "${1//-/_}"
      ;;
    *) return 1 ;;
  esac
}

test_package_path() {
  if [[ "$1" == root ]]; then
    printf '%s/tests\n' "$ROOT"
  elif [[ "$1" == destruction_benchmark ]]; then
    printf '%s/benchmarks/destruction\n' "$ROOT"
  elif [[ "$1" == convex_shards ]]; then
    printf '%s/benchmarks/convex_shards\n' "$ROOT"
  elif [[ "$1" == destruction_boundary || "$1" == destruction_physical_boundary || "$1" == fracture_jobs_boundary || "$1" == fracture_activation_boundary ]]; then
    printf '%s/tests/c_abi/%s_test.odin\n' "$ROOT" "$1"
  elif [[ "$1" == scene_stability ]]; then
    printf '%s/tools/physics/diagnostics/scene_stability\n' "$ROOT"
  elif [[ "$1" == benchmark_world_lifecycle ]]; then
    printf '%s/benchmarks/world_lifecycle\n' "$ROOT"
  elif [[ "$1" == benchmark_precision ]]; then
    printf '%s/benchmarks/large_world_precision\n' "$ROOT"
  elif [[ "$1" == simulation_stage_work || "$1" == solver_fixed_work ]]; then
    printf '%s/benchmarks/%s\n' "$ROOT" "$1"
  elif [[ "$1" == solver_contacts ]]; then
    printf '%s/tools/benchmark/solver_contacts\n' "$ROOT"
  elif [[ "$1" == benchmark_support ]]; then
    printf '%s/tools/benchmark/workload\n' "$ROOT"
  elif [[ "$1" == benchmark_abi_overhead ]]; then
    printf '%s/benchmarks/c_abi_overhead\n' "$ROOT"
  elif [[ "$1" == benchmark_quality ]]; then
    printf '%s/tools/benchmark/quality\n' "$ROOT"
  elif [[ "$1" == benchmark_query ]]; then
    printf '%s/benchmarks/query_extensions\n' "$ROOT"
  elif [[ "$1" == benchmark_spatial_query ]]; then
    printf '%s/benchmarks/spatial_query_batch\n' "$ROOT"
  elif [[ "$1" == benchmark_report ]]; then
    printf '%s/tools/benchmark/report\n' "$ROOT"
  elif [[ "$1" == physics_viewer ]]; then
    printf '%s/tools/physics/viewer\n' "$ROOT"
  else
    printf '%s/tests/%s\n' "$ROOT" "$1"
  fi
}

validate_positive_integer() {
  [[ "$1" =~ ^[1-9][0-9]*$ ]]
}

validate_test_selector_list() {
  [[ "$1" =~ ^[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)?(,[A-Za-z_][A-Za-z0-9_]*(\.[A-Za-z_][A-Za-z0-9_]*)?)*$ ]]
}

validate_test_thread_count() {
  validate_positive_integer "$1" && ((10#$1 <= AVAILABLE_WORKER_COUNT))
}

run_test_package() {
  local package="$1"
  local configuration="$2"
  local test_names="${3:-}"
  local test_threads="${4:-$ODIN_TEST_THREADS}"
  local path
  path="$(test_package_path "$package")"
  local precision="${5:-float32}"
  local math_checks="${6:-off}"
  local precision_candidate="${7:-}"
  local timeout_seconds="${8:-}"
  local destruction_api="${9:-session}"
  if [[ "$package" == benchmark_precision ]]; then package="benchmark_precision/$precision_candidate"; fi
  configure_odin_profile tests "$package" "$configuration" "$precision" "$math_checks"
  case "$package" in
    benchmark_report|collections|utilities_bundles|utilities_math|utilities_memory|tasking_multi|tasking_single|intrinsics|layout) ;;
    *) ODIN_PROFILE_ARGUMENTS+=(-define:ENTASIS_PRECISION="$precision") ;;
  esac
  if [[ "$math_checks" == on ]]; then
    case "$package" in
      collections|utilities_memory|tasking_multi|tasking_single) ;;
      *) ODIN_PROFILE_ARGUMENTS+=(-define:CHECKMATH=1) ;;
    esac
  fi
  printf '[test] %s\n' "$package"
  local arguments=(
    test "$path"
    -out:"$ODIN_PROFILE_OUTPUT"
    -keep-executable
    -collection:entasis="$ROOT/src"
    -target:"$ODIN_TARGET"
    -microarch:"$ODIN_MICROARCH"
    "${ODIN_PROFILE_ARGUMENTS[@]}"
    -vet
    -warnings-as-errors
    -thread-count:"$ODIN_THREAD_COUNT"
    -linker:lld
    -define:ODIN_TEST_THREADS="$test_threads"
    -define:ODIN_TEST_FANCY=false
  )
  case "$package" in
    public_api|destruction|physics_visuals|physics_viewer|benchmark_*|scene_stability|solver_contacts|simulation_stage_work|solver_fixed_work|destruction_benchmark|convex_shards)
      arguments+=("-collection:entasis_tools=$ROOT/tools" "-collection:entasis_examples=$ROOT/examples") ;;
  esac
  if [[ "$path" == *.odin ]]; then arguments+=(-file); fi
  if [[ "$package" == destruction_benchmark ]]; then arguments+=("-define:ENTASIS_DESTRUCTION_API=$destruction_api"); fi
  if [[ -n "$precision_candidate" ]]; then arguments+=(-define:ENTASIS_PRECISION_CANDIDATE="$precision_candidate"); fi
  if [[ "$package" == scene_stability ]]; then arguments+=(-define:ENTASIS_BENCHMARK_COMPONENTS=common); fi
  if [[ -n "$test_names" ]]; then
    arguments+=( -define:ODIN_TEST_NAMES="$test_names" )
  fi
  if [[ -n "$timeout_seconds" || -n "$test_names" ]]; then
    local log_prefix="$ODIN_PROFILE_OUTPUT.test.$(date -u +%Y%m%dT%H%M%S%N)"
    printf 'TEST_LOG prefix=%s deadline_seconds=%s\n' "$log_prefix" "${timeout_seconds:-default}"
    printf '%s\n' "${arguments[@]}" > "$log_prefix.arguments.txt"
    local status=0
    if [[ -n "$timeout_seconds" ]]; then
      timeout --kill-after=5s "$timeout_seconds" "$ODIN_BIN" "${arguments[@]}" > "$log_prefix.stdout.txt" 2> "$log_prefix.stderr.txt" || status=$?
    elif [[ "$package" == physics_viewer ]]; then
      timeout --foreground 180 "$ODIN_BIN" "${arguments[@]}" > "$log_prefix.stdout.txt" 2> "$log_prefix.stderr.txt" || status=$?
    else
      "$ODIN_BIN" "${arguments[@]}" > "$log_prefix.stdout.txt" 2> "$log_prefix.stderr.txt" || status=$?
    fi
    cat "$log_prefix.stdout.txt" "$log_prefix.stderr.txt"
    if [[ -n "$timeout_seconds" ]] && ((status == 124 || status == 137)); then
      printf 'TEST_TIMEOUT exit_code=%s deadline_seconds=%s forced_cleanup_seconds=5\n' "$status" "$timeout_seconds" > "$log_prefix.timeout.txt"
    fi
    if ((status == 0)) && grep -q '^No test found for the name: "' "$log_prefix.stdout.txt" "$log_prefix.stderr.txt"; then
      printf 'TEST_SELECTION_INVALID package=%s requested=%s log_prefix=%s\n' "$package" "$test_names" "$log_prefix" >&2
      return 2
    fi
    return "$status"
  elif [[ "$package" == physics_viewer ]]; then
    timeout --foreground 180 "$ODIN_BIN" "${arguments[@]}"
  else
    "$ODIN_BIN" "${arguments[@]}"
  fi
}

run_codegen_package() {
  local package="$1"
  local configuration="$2"
  configure_odin_profile codegen "$package" "$configuration"
  ODIN_PROFILE_ARGUMENTS+=(-define:ENTASIS_PRECISION=float32)
  printf '[codegen] %s\n' "$package"
  "$ODIN_BIN" build "$ROOT/tests/$package" \
    -out:"$ODIN_PROFILE_OUTPUT" \
    -collection:entasis="$ROOT/src" \
    -target:"$ODIN_TARGET" \
    -microarch:"$ODIN_MICROARCH" \
    "${ODIN_PROFILE_ARGUMENTS[@]}" \
    -vet \
    -warnings-as-errors \
    -thread-count:"$ODIN_THREAD_COUNT" \
    -linker:lld
  "$ODIN_PROFILE_OUTPUT"
}
