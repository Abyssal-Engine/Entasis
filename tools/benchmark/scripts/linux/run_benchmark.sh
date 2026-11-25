#!/usr/bin/env bash
set -euo pipefail
preparation_start="$(date +%s%N)"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../build/scripts/linux/odin_build.sh"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/packages.sh"
source "$ROOT/tools/benchmark/scripts/linux/build_support.sh"

destruction_execution=caller
destruction_api=session
baseline_destruction_api=lowlevel
processor_affinity=""
timeout_seconds=""
baseline_root=""
declare -A control_seen=()
precision="float32"
precision_count=0
scene=""
scene_count=0
package=""
package_count=0
runs=""
runs_count=0
workers_csv=""
workers_count=0
configuration="release"
configuration_count=0
declare -A workload_options=()
workload_arguments=()
reproduction_options=()
variant=""
components=all
components_count=0
record=off
compression=lz4
memory_mib=512
declare -A recording_seen=()
while (($# > 0)); do
  case "$1" in
    --destruction-execution|--destruction-api|--baseline-destruction-api|--processor-affinity|--timeout-seconds|--baseline-root)
      option="$1"
      [[ -z "${control_seen[$option]:-}" ]] || fail_usage "duplicate option: $option"
      control_seen[$option]=1
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$option requires a value"
      case "$option" in
        --destruction-execution) destruction_execution="$2" ;;
        --destruction-api) destruction_api="$2" ;;
        --baseline-destruction-api) baseline_destruction_api="$2" ;;
        --processor-affinity) processor_affinity="$2" ;;
        --timeout-seconds) timeout_seconds="$2" ;;
        --baseline-root) baseline_root="$2" ;;
      esac
      shift 2
      ;;
    --scene|--precision)
      option="$1"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$option requires a value"
      if [[ "$option" == --scene ]]; then
        ((scene_count += 1))
        ((scene_count == 1)) || fail_usage "--scene may be supplied only once"
        scene="$2"
      else
        ((precision_count += 1))
        ((precision_count == 1)) || fail_usage "--precision may be supplied only once"
        precision="$2"
      fi
      shift 2
      ;;
    --record|--compression|--memory-mib)
      [[ -z "${recording_seen[$1]+present}" ]] || fail_usage "$1 may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$1 requires a value"
      recording_seen[$1]=1
      case "$1" in
        --record) record="$2" ;;
        --compression) compression="$2" ;;
        --memory-mib) memory_mib="$2" ;;
      esac
      shift 2
      ;;
    --components)
      ((components_count += 1))
      ((components_count == 1)) || fail_usage "--components may be supplied only once"
      (($# >= 2)) && [[ "$2" == common || "$2" == all ]] || fail_usage "--components requires common or all"
      components="$2"
      shift 2
      ;;
    --verify)
      [[ -z "${workload_options[verify]+present}" ]] || fail_usage "--verify may be supplied only once"
      (($# >= 2)) && [[ "$2" == on || "$2" == off ]] || fail_usage "--verify requires on or off"
      workload_options[verify]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--verify=$2")
      shift 2
      ;;
    --package)
      ((package_count += 1))
      ((package_count <= 1)) || fail_usage "--package may be supplied only once"
      (($# >= 2)) || fail_usage "--package requires a value"
      package="$2"
      shift 2
      ;;
    --runs)
      ((runs_count += 1))
      ((runs_count <= 1)) || fail_usage "--runs may be supplied only once"
      (($# >= 2)) || fail_usage "--runs requires a value"
      runs="$2"
      shift 2
      ;;
    --workers)
      ((workers_count += 1))
      ((workers_count <= 1)) || fail_usage "--workers may be supplied only once"
      (($# >= 2)) || fail_usage "--workers requires a value"
      workers_csv="$2"
      shift 2
      ;;
    --configuration)
      ((configuration_count += 1))
      ((configuration_count <= 1)) || fail_usage "--configuration may be supplied only once"
      (($# >= 2)) || fail_usage "--configuration requires a value"
      configuration="$2"
      shift 2
      ;;
    --shape)
      [[ -z "${workload_options[shape]+present}" ]] || fail_usage "--shape may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--shape requires a value"
      workload_options[shape]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--shape=$2")
      shift 2
      ;;
    --static-shape)
      [[ -z "${workload_options[static-shape]+present}" ]] || fail_usage "--static-shape may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--static-shape requires a value"
      workload_options[static-shape]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--static-shape=$2")
      shift 2
      ;;
    --shape-size)
      [[ -z "${workload_options[shape-size]+present}" ]] || fail_usage "--shape-size may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--shape-size requires a value"
      workload_options[shape-size]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--shape-size=$2")
      shift 2
      ;;
    --density)
      [[ -z "${workload_options[density]+present}" ]] || fail_usage "--density may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--density requires a value"
      workload_options[density]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--density=$2")
      shift 2
      ;;
    --layout-scale)
      [[ -z "${workload_options[layout-scale]+present}" ]] || fail_usage "--layout-scale may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--layout-scale requires a value"
      workload_options[layout-scale]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--layout-scale=$2")
      shift 2
      ;;
    --steps)
      [[ -z "${workload_options[steps]+present}" ]] || fail_usage "--steps may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--steps requires a value"
      workload_options[steps]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--steps=$2")
      shift 2
      ;;
    --timestep-hz)
      [[ -z "${workload_options[timestep-hz]+present}" ]] || fail_usage "--timestep-hz may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--timestep-hz requires a value"
      workload_options[timestep-hz]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--timestep-hz=$2")
      shift 2
      ;;
    --warmup-steps)
      [[ -z "${workload_options[warmup-steps]+present}" ]] || fail_usage "--warmup-steps may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--warmup-steps requires a value"
      workload_options[warmup-steps]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--warmup-steps=$2")
      shift 2
      ;;
    --velocity-iterations)
      [[ -z "${workload_options[velocity-iterations]+present}" ]] || fail_usage "--velocity-iterations may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--velocity-iterations requires a value"
      workload_options[velocity-iterations]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--velocity-iterations=$2")
      shift 2
      ;;
    --substeps)
      [[ -z "${workload_options[substeps]+present}" ]] || fail_usage "--substeps may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--substeps requires a value"
      workload_options[substeps]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--substeps=$2")
      shift 2
      ;;
    --sleep)
      [[ -z "${workload_options[sleep]+present}" ]] || fail_usage "--sleep may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--sleep requires a value"
      workload_options[sleep]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--sleep=$2")
      shift 2
      ;;
    --grid)
      [[ -z "${workload_options[grid]+present}" ]] || fail_usage "--grid may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--grid requires a value"
      workload_options[grid]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--grid=$2")
      shift 2
      ;;
    --spacing)
      [[ -z "${workload_options[spacing]+present}" ]] || fail_usage "--spacing may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--spacing requires a value"
      workload_options[spacing]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--spacing=$2")
      shift 2
      ;;
    --spawn-height)
      [[ -z "${workload_options[spawn-height]+present}" ]] || fail_usage "--spawn-height may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--spawn-height requires a value"
      workload_options[spawn-height]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--spawn-height=$2")
      shift 2
      ;;
    --container-size)
      [[ -z "${workload_options[container-size]+present}" ]] || fail_usage "--container-size may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--container-size requires a value"
      workload_options[container-size]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--container-size=$2")
      shift 2
      ;;
    --island-grid)
      [[ -z "${workload_options[island-grid]+present}" ]] || fail_usage "--island-grid may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--island-grid requires a value"
      workload_options[island-grid]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--island-grid=$2")
      shift 2
      ;;
    --island-spacing)
      [[ -z "${workload_options[island-spacing]+present}" ]] || fail_usage "--island-spacing may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--island-spacing requires a value"
      workload_options[island-spacing]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--island-spacing=$2")
      shift 2
      ;;
    --floor-size)
      [[ -z "${workload_options[floor-size]+present}" ]] || fail_usage "--floor-size may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--floor-size requires a value"
      workload_options[floor-size]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--floor-size=$2")
      shift 2
      ;;
    --rows)
      [[ -z "${workload_options[rows]+present}" ]] || fail_usage "--rows may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--rows requires a value"
      workload_options[rows]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--rows=$2")
      shift 2
      ;;
    --projectile-count)
      [[ -z "${workload_options[projectile-count]+present}" ]] || fail_usage "--projectile-count may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-count requires a value"
      workload_options[projectile-count]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-count=$2")
      shift 2
      ;;
    --launch-step)
      [[ -z "${workload_options[launch-step]+present}" ]] || fail_usage "--launch-step may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--launch-step requires a value"
      workload_options[launch-step]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--launch-step=$2")
      shift 2
      ;;
    --projectile-radius)
      [[ -z "${workload_options[projectile-radius]+present}" ]] || fail_usage "--projectile-radius may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-radius requires a value"
      workload_options[projectile-radius]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-radius=$2")
      shift 2
      ;;
    --projectile-density)
      [[ -z "${workload_options[projectile-density]+present}" ]] || fail_usage "--projectile-density may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-density requires a value"
      workload_options[projectile-density]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-density=$2")
      shift 2
      ;;
    --projectile-center)
      [[ -z "${workload_options[projectile-center]+present}" ]] || fail_usage "--projectile-center may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-center requires a value"
      workload_options[projectile-center]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-center=$2")
      shift 2
      ;;
    --projectile-spacing)
      [[ -z "${workload_options[projectile-spacing]+present}" ]] || fail_usage "--projectile-spacing may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-spacing requires a value"
      workload_options[projectile-spacing]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-spacing=$2")
      shift 2
      ;;
    --projectile-velocity)
      [[ -z "${workload_options[projectile-velocity]+present}" ]] || fail_usage "--projectile-velocity may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--projectile-velocity requires a value"
      workload_options[projectile-velocity]="$2"
      reproduction_options+=("$1" "$2")
      workload_arguments+=("--projectile-velocity=$2")
      shift 2
      ;;
    --variant)
      [[ -z "${workload_options[variant]+present}" ]] || fail_usage "--variant may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--variant requires a value"
      workload_options[variant]="$2"
      reproduction_options+=("$1" "$2")
      variant="$2"
      shift 2
      ;;
    *) fail_usage "unknown option: $1" ;;
  esac
done

((package_count == 1)) || fail_usage "missing required --package <package>"
((runs_count == 1)) || fail_usage "missing required --runs <n>"
((workers_count == 1)) || fail_usage "missing required --workers <csv>"
if ((components_count > 0)); then [[ "$package" == contact_islands ]] || fail_usage "--components requires contact_islands"; fi
benchmark_exists "$package" || fail_usage "unknown benchmark package: $package"
case "$precision" in float32|mixed64) ;; *) fail_usage "--precision must be float32 or mixed64" ;; esac
case "$package" in
  destruction)
    scene="${scene:-all}"
    case "$scene" in all|undamaged16|undamaged64|single64|burst64|fixed64|deferred64|runtime64|runtime256|compound_unused|compound_idle|burst256|mixed64|independent64|geometry_fixed|job_cook_fixed|prepare_fixed|packing_geometry_fixed|packing_job_cook_fixed|inertia_job_cook_fixed|inertia_prepare_fixed|batch_fixed|lifecycle_fixed) ;; *) fail_usage "unknown destruction scene: $scene" ;; esac
    ;;
  convex_shards)
    scene="${scene:-hull_pairs}"
    case "$scene" in hull_pairs|box_hull_pairs|box_hull_manifold|box_hull_support) ;; *) fail_usage "unknown convex_shards scene: $scene" ;; esac
    ;;
  *) ((scene_count == 0)) || fail_usage "--scene requires destruction or convex_shards" ;;
esac
if [[ "$package" == destruction || "$package" == convex_shards ]]; then
  [[ "$precision" == float32 ]] || fail_usage "destruction and convex_shards require float32"
  workload_arguments+=("--scene=$scene")
fi
[[ "$destruction_execution" == caller || "$destruction_execution" == mailbox ]] || fail_usage "--destruction-execution requires caller|mailbox"
[[ "$destruction_api" == lowlevel || "$destruction_api" == session ]] || fail_usage "--destruction-api requires lowlevel|session"
[[ -z "${control_seen[--destruction-execution]:-}" || "$package/$scene" == destruction/batch_fixed ]] || fail_usage "--destruction-execution requires destruction batch_fixed"
[[ -z "${control_seen[--destruction-api]:-}" || "$package/$scene" == destruction/lifecycle_fixed ]] || fail_usage "--destruction-api requires destruction lifecycle_fixed"
[[ "$baseline_destruction_api" == lowlevel || "$baseline_destruction_api" == session ]] || fail_usage "--baseline-destruction-api requires lowlevel|session"
if [[ -n "${control_seen[--baseline-destruction-api]:-}" ]]; then
  [[ "$package/$scene" == destruction/lifecycle_fixed && -n "$baseline_root" && "$destruction_api" == session && "$destruction_execution" == caller ]] || fail_usage "--baseline-destruction-api requires destruction lifecycle_fixed, --baseline-root and session/caller candidate"
fi
if [[ "$package" == destruction && ( "$scene" == batch_fixed || "$scene" == lifecycle_fixed ) ]]; then
  [[ "$runs" == 5 && "$workers_csv" =~ ^[1-9][0-9]?$ && "$record" == off ]] && ((workers_csv <= 32)) || fail_usage "destruction controls require five runs, one worker in 1..32 and record off"
  [[ "$timeout_seconds" =~ ^[1-9][0-9]{0,3}$ ]] && ((timeout_seconds <= 3600)) || fail_usage "destruction controls require --timeout-seconds 1..3600"
  [[ "$processor_affinity" =~ ^[1-9][0-9]{0,19}$ ]] || fail_usage "destruction controls require a positive UInt64 --processor-affinity"
  [[ ${#processor_affinity} -lt 20 || "$processor_affinity" < 18446744073709551616 ]] || fail_usage "affinity exceeds UInt64"
  command -v taskset >/dev/null || fail_usage "taskset is required for bounded destruction placement"
  command -v timeout >/dev/null || fail_usage "timeout is required for bounded destruction execution"
  affinity_hex="$(printf '%x' "$processor_affinity")"
  eligible_hex="$(taskset -p $$)"
  eligible_hex="${eligible_hex##*: }"
  if ((${#eligible_hex} > 16)); then eligible_hex="${eligible_hex: -16}"; fi
  mask=$((16#$affinity_hex))
  eligible=$((16#$eligible_hex))
  (( (mask & eligible) == mask )) || fail_usage "affinity is outside this process's eligible CPUs"
  selected=0
  for ((bit=0; bit<64; bit++)); do selected=$((selected + ((mask >> bit) & 1))); done
  ((selected >= workers_csv)) || fail_usage "affinity has fewer eligible CPUs than workers"
  if [[ -n "$baseline_root" ]]; then
    [[ "$baseline_root" == /* && -d "$baseline_root" && "$destruction_api" == session ]] || fail_usage "paired control requires an existing absolute baseline and session candidate"
  fi
elif ((${#control_seen[@]} > 0)); then
  fail_usage "destruction execution/API and bounded paired options require batch_fixed or lifecycle_fixed"
fi
validate_positive_int32 "$runs" || fail_usage "runs must be an integer in 1..2147483647"
case "$package/$scene" in
  destruction/*_fixed|convex_shards/box_hull_pairs|convex_shards/box_hull_manifold|convex_shards/box_hull_support)
    [[ "$runs" == 5 ]] || fail_usage "fixed destruction and Box-Hull controls require exactly five runs"
    ;;
esac
[[ "$workers_csv" =~ ^[1-9][0-9]*(,[1-9][0-9]*)*$ ]] || fail_usage "invalid worker list: $workers_csv"
case "$configuration" in
  development|release) ;;
  "") fail_usage "--configuration requires a non-empty value" ;;
  *) fail_usage "unknown configuration: $configuration" ;;
esac
IFS=',' read -r -a workers <<< "$workers_csv"
declare -A seen_workers=()
for worker_count in "${workers[@]}"; do
  validate_worker_count "$worker_count" || fail_usage "worker $worker_count exceeds the $AVAILABLE_WORKER_COUNT CPUs available to this process"
  [[ -z "${seen_workers[$worker_count]:-}" ]] || fail_usage "duplicate worker count: $worker_count"
  seen_workers[$worker_count]=1
done
case "$package" in
  container|contact_islands|pyramid)
    [[ -n "${workload_options[shape]:-}" && -n "$variant" ]] || fail_usage "--shape and --variant are required"
    ;;
  *) ((${#workload_options[@]} == 0)) || fail_usage "shape/configuration/variant options require container, contact_islands or pyramid" ;;
esac
if [[ -n "$variant" ]]; then
  [[ "$variant" =~ ^[A-Za-z0-9][A-Za-z0-9._-]*$ ]] || fail_usage "invalid variant: $variant"
fi
number_pattern='[+-]?([0-9]+([.][0-9]*)?|[.][0-9]+)([eE][+-]?[0-9]+)?'
for option in "${!workload_options[@]}"; do
  value="${workload_options[$option]}"
  case "$option" in
    shape) [[ "$value" =~ ^(box|sphere|capsule|cylinder|hull)$ ]] || fail_usage "invalid --shape" ;;
    static-shape) [[ "$value" =~ ^(box|hull)$ ]] || fail_usage "invalid --static-shape" ;;
    verify) [[ "$value" == on || "$value" == off ]] || fail_usage "invalid --verify" ;;
    sleep) [[ "$value" =~ ^(enabled|disabled)$ ]] || fail_usage "invalid --sleep" ;;
    variant) ;;
    grid) [[ "$value" =~ ^[0-9]+,[0-9]+,[0-9]+$ ]] || fail_usage "invalid --grid" ;;
    island-grid) [[ "$value" =~ ^[0-9]+,[0-9]+$ ]] || fail_usage "invalid --island-grid" ;;
    steps|timestep-hz|warmup-steps|velocity-iterations|substeps|rows|projectile-count|launch-step)
      [[ "$value" =~ ^[0-9]+$ ]] || fail_usage "invalid --$option" ;;
    shape-size|spacing|container-size|floor-size|projectile-center|projectile-spacing|projectile-velocity)
      [[ "$value" =~ ^$number_pattern,$number_pattern,$number_pattern$ ]] || fail_usage "invalid --$option" ;;
    island-spacing) [[ "$value" =~ ^$number_pattern,$number_pattern$ ]] || fail_usage "invalid --$option" ;;
    *) [[ "$value" =~ ^$number_pattern$ ]] || fail_usage "invalid --$option" ;;
  esac
  case "$option" in
    container-size) [[ "$package" == container ]] || fail_usage "--$option is container-only" ;;
    island-grid|island-spacing) [[ "$package" == contact_islands ]] || fail_usage "--$option is contact_islands-only" ;;
    floor-size) [[ "$package" != container ]] || fail_usage "--floor-size is not a container option" ;;
    grid|spacing|spawn-height) [[ "$package" != pyramid ]] || fail_usage "--$option is not a pyramid option" ;;
    rows|projectile-*|launch-step) [[ "$package" == pyramid ]] || fail_usage "--$option is pyramid-only" ;;
  esac
done
[[ "$record" == off || "$record" == on ]] || fail_usage "--record must be off or on"
[[ "$compression" == lz4 || "$compression" == lz4hc ]] || fail_usage "invalid compression"
[[ "$memory_mib" =~ ^[0-9]{1,5}$ ]] && ((10#$memory_mib >= 64 && 10#$memory_mib <= 16384)) || fail_usage "invalid memory budget"
recording_capable=unavailable
case "$package" in
  container|contact_islands|pyramid|ragdoll_stair_tumble|noncontact_constraint_mix|noncontact_fallback_smoke) recording_capable=available ;;
esac
[[ "$record" == off || "$recording_capable" == available ]] || fail_usage "recording unsupported for this package"
if [[ "$record" == off && ( -n "${recording_seen[--compression]+present}" || -n "${recording_seen[--memory-mib]+present}" ) ]]; then
  fail_usage "recording settings require --record on"
fi
case "$package" in
  container|contact_islands|pyramid)
    if [[ -z "${workload_options[verify]+present}" ]]; then
      workload_arguments+=("--verify=on")
      reproduction_options+=(--verify on)
    fi
    ;;
esac
binary="$(benchmark_binary "$package" "$configuration" "$record" "$components" "$precision" "" "$destruction_api")"
baseline_binary=""
if [[ -n "$baseline_root" ]]; then
  baseline_image="$binary"
  if [[ "$scene" == lifecycle_fixed ]]; then baseline_image="$(benchmark_binary "$package" "$configuration" off "$components" "$precision" "" "$baseline_destruction_api")"; fi
  baseline_binary="$baseline_root/${baseline_image#"$ROOT/"}"
  [[ -x "$baseline_binary" ]] || fail_usage "missing prepared baseline artifact: $baseline_binary"
fi
reporter="$(benchmark_reporter_binary "$configuration")"
build_command="./tools/benchmark/scripts/linux/build_benchmarks.sh --package $package --configuration $configuration --precision $precision --record $record"
if [[ "$package" == destruction ]]; then build_command+=" --destruction-api $destruction_api"; fi
if ((components_count > 0)); then build_command+=" --components $components"; fi
[[ -x "$binary" ]] || fail_usage "missing benchmark binary: $binary. Build with: $build_command"
[[ -x "$reporter" ]] || fail_usage "missing benchmark reporter: $reporter. Build with: $build_command"
compiler_version="Unavailable (reused producer binary)"
operating_system="$(uname -srmo)"
processor="$(awk -F ': ' '/^model name/{print $2; exit}' /proc/cpuinfo)"
[[ -n "$processor" ]] || fail_usage "required processor provenance is unavailable"
logical_processors="$AVAILABLE_WORKER_COUNT"
result_package="$package"
if [[ -n "$scene" ]]; then result_package+="/$scene/$precision"; fi
if [[ -n "$variant" ]]; then result_package+="/$variant"; fi
result_parent="$ROOT/build/benchmark-results/linux_amd64/$result_package/$configuration"
mkdir -p "$result_parent"
pending="$(mktemp -d "$result_parent/$(date -u +%Y%m%dT%H%M%SZ).XXXXXXXX.pending")"
current="${pending%.pending}"
if [[ -n "$baseline_root" ]]; then mkdir "$pending/baseline"; fi
export MALLOC_ARENA_MAX=1
printf 'BENCHMARK_RUN_CONFIG package=%s configuration=%s pending=%s\n' \
  "$package" "$configuration" "$pending"
printf 'BENCHMARK_PREPARED elapsed_ms=%s\n' "$(( ( $(date +%s%N) - preparation_start ) / 1000000 ))"
workload_start="$(date +%s%N)"
for worker_count in "${workers[@]}"; do
  output="$pending/workers-${worker_count}.csv"
  for ((run_index = 1; run_index <= runs; ++run_index)); do
    printf '[benchmark] %s workers=%s run=%s/%s\n' "$package" "$worker_count" "$run_index" "$runs"
    recording_arguments=()
    if [[ "$recording_capable" == available ]]; then
      recording_arguments+=("--record=$record")
      if [[ "$record" == on ]]; then
        recording_arguments+=("--recording-output=$pending/workers-$worker_count-sample-$run_index.epr" "--compression=$compression" "--memory-mib=$memory_mib")
      fi
    fi
    arms=(candidate)
    if [[ -n "$baseline_root" ]]; then
      if ((run_index % 2 == 1)); then arms=(baseline candidate); else arms=(candidate baseline); fi
    fi
    for arm in "${arms[@]}"; do
      arm_binary="$binary"
      arm_pending="$pending"
      execution="$destruction_execution"
      if [[ "$arm" == baseline ]]; then
        arm_binary="$baseline_binary"
        arm_pending="$pending/baseline"
        execution=caller
      fi
      output="$arm_pending/workers-${worker_count}.csv"
      stdout="$arm_pending/workers-$worker_count-run-$run_index.stdout.txt"
      stderr="$arm_pending/workers-$worker_count-run-$run_index.stderr.txt"
      child_status=0
      control_arguments=()
      if [[ "$package/$scene" == destruction/batch_fixed ]]; then control_arguments+=("--destruction-execution=$execution"); fi
      if [[ -n "$processor_affinity" ]]; then
        remaining=$((900 - ( $(date +%s%N) - workload_start ) / 1000000000))
        if ((remaining <= 0)); then printf 'BENCHMARK_TIMEOUT before_launch arm=%s run=%s\n' "$arm" "$run_index" >"$stderr"; exit 124; fi
        child_timeout="$timeout_seconds"
        if ((remaining < child_timeout)); then child_timeout="$remaining"; fi
        timeout --foreground --kill-after=5 "$child_timeout" taskset "$affinity_hex" bash -c '
          requested="$1"; worker="$2"; shift 2
          actual="$(taskset -p $$)"; actual="${actual##*: }"
          printf -v effective "%u" "$((16#$actual))"
          printf "PROCESS_AFFINITY requested=%s effective=%s pid=%s workers=%s\n" "$requested" "$effective" "$$" "$worker"
          [[ "$effective" == "$requested" ]] || exit 2
          exec "$@"
        ' destruction-producer "$processor_affinity" "$worker_count" "$arm_binary" --worker-count="$worker_count" --output="$output" "${workload_arguments[@]}" "${control_arguments[@]}" >"$stdout" 2>"$stderr" || child_status=$?
      else
        "$arm_binary" --worker-count="$worker_count" --output="$output" "${workload_arguments[@]}" "${recording_arguments[@]}" >"$stdout" 2>"$stderr" || child_status=$?
      fi
      cat "$stdout"
      cat "$stderr" >&2
      if ((child_status != 0)); then exit "$child_status"; fi
      if [[ -n "$processor_affinity" ]]; then
        expected_api="$destruction_api"
        if [[ "$arm" == baseline && "$scene" == lifecycle_fixed ]]; then expected_api="$baseline_destruction_api"; fi
        expected_execution=caller
        if [[ "$scene" == batch_fixed ]]; then expected_execution="$execution"; fi
        awk -F, -v scene="$scene" -v api="$expected_api" -v execution="$expected_execution" -v worker="$worker_count" -v samples="$run_index" '
          NR == 1 { for (i=1; i<=NF; i++) columns[$i]=i }
          NR > 1 { if ($columns["scene"] != scene || $columns["precision"] != "float32" || $columns["worker_count"] != worker || $columns["destruction_api"] != api || $columns["destruction_execution"] != execution) failed=1 }
          END { if (NR != samples+1 || failed) exit 1 }
        ' "$output" || { printf 'destruction producer identity/count mismatch: %s\n' "$output" >&2; exit 1; }
      fi
    done
    if [[ "$recording_capable" == available ]]; then
      header="$(head -n 1 "$output")"
      header="${header%$'\r'}"
      [[ "$header" == *,recording_path,recording_component,recording_mode,timing_method ]] || { printf 'producer recording capability missing\n' >&2; exit 1; }
      [[ "$(wc -l < "$output")" -eq $((run_index + 1)) ]] || { printf 'unexpected sample count\n' >&2; exit 1; }
      last_row="$(tail -n 1 "$output")"
      last_row="${last_row%$'\r'}"
      actual_mode="${last_row%,*}"; actual_mode="${actual_mode##*,}"
      [[ "$actual_mode" == "$record" ]] || { printf 'producer recording mode mismatch\n' >&2; exit 1; }
    fi
    if [[ "$record" == on ]]; then
      actual_path="${last_row%,*,*,*}"; actual_path="${actual_path##*,}"
      [[ "$actual_path" == "workers-$worker_count-sample-$run_index.epr" ]] || { printf 'recording does not belong to this sample\n' >&2; exit 1; }
      [[ -f "$pending/workers-$worker_count-sample-$run_index.epr" ]] || { printf 'missing finalized recording\n' >&2; exit 1; }
    fi
  done
done
canonical_command="./tools/benchmark/scripts/linux/run_benchmark.sh --package $package --runs $runs --workers $workers_csv --configuration $configuration"
canonical_command+=" --precision $precision"
if [[ -n "$scene" ]]; then canonical_command+=" --scene $scene"; fi
if [[ "$package/$scene" == destruction/batch_fixed ]]; then canonical_command+=" --destruction-execution $destruction_execution"; fi
if [[ "$package/$scene" == destruction/lifecycle_fixed ]]; then canonical_command+=" --destruction-api $destruction_api"; fi
if [[ -n "${control_seen[--baseline-destruction-api]:-}" ]]; then canonical_command+=" --baseline-destruction-api $baseline_destruction_api"; fi
if [[ -n "$processor_affinity" ]]; then canonical_command+=" --processor-affinity $processor_affinity --timeout-seconds $timeout_seconds"; fi
if [[ -n "$baseline_root" ]]; then printf -v quoted_baseline '%q' "$baseline_root"; canonical_command+=" --baseline-root $quoted_baseline"; fi
if ((components_count > 0)); then canonical_command+=" --components $components"; fi
canonical_command+=" --record $record"
if [[ "$record" == on ]]; then canonical_command+=" --compression $compression --memory-mib $memory_mib"; fi
for option in "${reproduction_options[@]}"; do
  printf -v quoted_option '%q' "$option"
  canonical_command+=" $quoted_option"
done
report_options=()
if [[ -n "$baseline_root" ]]; then report_options+=(--baseline-source "$pending/baseline"); fi
if [[ -n "$variant" ]]; then report_options+=(--variant "$variant"); fi
report_start="$(date +%s%N)"
printf 'BENCHMARK_STAGE stage=report workload_ms=%s\n' "$(( ( report_start - workload_start ) / 1000000 ))"
report_launch=("$reporter")
if [[ -n "$processor_affinity" ]]; then
  remaining=$((900 - ( $(date +%s%N) - workload_start ) / 1000000000))
  ((remaining > 0)) || { printf 'BENCHMARK_TIMEOUT before_report\n' >&2; exit 124; }
  report_launch=(timeout --foreground --kill-after=5 "$remaining" "$reporter")
fi
"${report_launch[@]}" "${report_options[@]}" \
  --source "$pending" \
  --package "$package" \
  --configuration "$configuration" \
  --runs "$runs" \
  --workers "$workers_csv" \
  --compiler-version "$compiler_version" \
  --operating-system "$operating_system" \
  --processor "$processor" \
  --logical-processors "$logical_processors" \
  --command "$canonical_command"
printf 'BENCHMARK_REPORT elapsed_ms=%s\n' "$(( ( $(date +%s%N) - report_start ) / 1000000 ))"
printf 'BENCHMARK_ELAPSED milliseconds=%s\n' "$(( ( $(date +%s%N) - workload_start ) / 1000000 ))"
[[ ! -e "$current" && ! -L "$current" ]] || {
  printf 'Completed benchmark destination already exists: %s\n' "$current" >&2
  exit 1
}
mv -T -- "$pending" "$current"
printf 'BENCHMARK_OK result=%s report=%s/README.md\n' "$current" "$current"
