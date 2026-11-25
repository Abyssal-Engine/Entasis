#!/usr/bin/env bash
BENCHMARK_PACKAGES=(
  awakening_duplicate_sets
  container
  contact_churn_grid_4k
  noncontact_constraint_mix
  noncontact_fallback_smoke
  shape_mixed_bounds
  spatial_query_trace
  spatial_query_batch
  contact_islands
  ragdoll_stair_tumble
  pyramid
)

benchmark_exists() {
  [[ "$1" != large_world_precision && "$1" != destruction && "$1" != convex_shards ]] || return 0
  local candidate
  for candidate in "${BENCHMARK_PACKAGES[@]}"; do
    [[ "$candidate" == "$1" ]] && return 0
  done
  return 1
}

validate_positive_integer() {
  [[ "$1" =~ ^[1-9][0-9]*$ ]]
}

validate_positive_int32() {
  local value="$1"
  validate_positive_integer "$value" || return 1
  if ((${#value} < 10)); then
    return 0
  fi
  ((${#value} == 10)) || return 1
  [[ "$value" < "2147483647" || "$value" == "2147483647" ]]
}

validate_worker_count() {
  validate_positive_integer "$1" && ((10#$1 <= AVAILABLE_WORKER_COUNT))
}
