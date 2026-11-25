#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/../../../build/scripts/linux/odin_build.sh"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/example_packages.sh"

precision="float32"
precision_count=0
odin=""
odin_count=0
configuration="development"
configuration_count=0
package=""
package_count=0
category="api"
category_count=0
skip_build="disabled"
skip_build_count=0
input_path=""
output_path=""
declare -A path_seen=()
while (($# > 0)); do
  case "$1" in
    --category)
      ((category_count += 1))
      ((category_count == 1)) || fail_usage "--category may be supplied only once"
      (($# >= 2)) && [[ "$2" == api || "$2" == showcase ]] || fail_usage "--category requires api|showcase"
      category="$2"
      shift 2
      ;;
    --input|--output)
      option="$1"
      [[ -z "${path_seen[$option]:-}" ]] || fail_usage "$option may be supplied only once"
      path_seen[$option]=1
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$option requires a value"
      if [[ "$option" == --input ]]; then input_path="$2"; else output_path="$2"; fi
      shift 2
      ;;
    --precision)
      ((precision_count += 1))
      ((precision_count == 1)) || fail_usage "--precision may be supplied only once"
      (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "--precision requires a value"
      precision="$2"
      shift 2
      ;;
    --odin)
      ((odin_count += 1))
      ((odin_count <= 1)) || fail_usage "--odin may be supplied only once"
      (($# >= 2)) && [[ "$2" != --* ]] || fail_usage "--odin requires a value"
      odin="$2"
      shift 2
      ;;
    --configuration)
      ((configuration_count += 1))
      ((configuration_count <= 1)) || fail_usage "--configuration may be supplied only once"
      (($# >= 2)) || fail_usage "--configuration requires a value"
      configuration="$2"
      shift 2
      ;;
    --package)
      ((package_count += 1))
      ((package_count <= 1)) || fail_usage "--package may be supplied only once"
      (($# >= 2)) || fail_usage "--package requires a value"
      package="$2"
      shift 2
      ;;
    --skip-build)
      ((skip_build_count += 1))
      ((skip_build_count <= 1)) || fail_usage "--skip-build may be supplied only once"
      skip_build="enabled"
      shift
      ;;
    *) fail_usage "unknown option: $1" ;;
  esac
done
if ((odin_count > 0)); then [[ -n "$odin" ]] || fail_usage "--odin requires a non-empty value"; fi
case "$configuration" in
  development|release|all) ;;
  "") fail_usage "--configuration requires a non-empty value" ;;
  *) fail_usage "unknown configuration: $configuration" ;;
esac
[[ -z "$input_path" || -z "$output_path" ]] || fail_usage "--input and --output cannot be combined"
[[ "$category" == api || -z "$input_path$output_path" ]] || fail_usage "--input and --output require category api"
if [[ -n "$input_path" ]]; then [[ "$package" == destruction_prefractured ]] || fail_usage "--input requires explicit destruction_prefractured"; fi
if [[ -n "$output_path" ]]; then
  [[ "$package" == destruction_cook ]] || fail_usage "--output requires explicit destruction_cook"
  [[ "$configuration" != all ]] || fail_usage "--output requires one configuration"
fi
if ((package_count > 0)); then example_exists "$package" "$category" || fail_usage "unknown $category example package: $package"; fi
if ((package_count > 0)); then
  packages=("$package")
else
  package_names="$(example_packages "$category")"
  mapfile -t packages <<< "$package_names"
fi
case "$precision" in float32|mixed64) ;; *) fail_usage "--precision must be float32 or mixed64" ;; esac
if [[ "$precision" == mixed64 ]]; then
  for selected_package in "${packages[@]}"; do
    [[ "$selected_package" != destruction_cook && "$selected_package" != destruction_prefractured && "$selected_package" != destruction_citadel && "$selected_package" != destruction_slice && "$selected_package" != destruction_connectivity && "$selected_package" != destruction_blast_cover && "$selected_package" != destruction_moving_front && "$selected_package" != destruction_precision_breach ]] || fail_usage "destruction examples require float32"
  done
fi
configurations=("$configuration")
if [[ "$configuration" == all ]]; then configurations=(development release); fi

if [[ "$skip_build" == disabled ]]; then
  build_arguments=(--configuration "$configuration" --precision "$precision" --category "$category")
  if ((odin_count > 0)); then build_arguments+=(--odin "$odin"); fi
  if ((package_count > 0)); then build_arguments+=(--package "$package"); fi
  "$ROOT/build_odin_linux.sh" "${build_arguments[@]}"
fi

for selected_configuration in "${configurations[@]}"; do
  for selected_package in "${packages[@]}"; do
    binary="$(example_binary "$selected_package" "$selected_configuration" "$precision" "$category")"
    [[ -x "$binary" ]] || fail_usage "missing example binary: $binary"
    printf '[example run] %s configuration=%s executable=%s\n' \
      "$selected_package" "$selected_configuration" "$binary"
    run_arguments=()
    if [[ -n "$input_path" ]]; then
      [[ "$input_path" == /* ]] || input_path="$ROOT/$input_path"
      run_arguments=(--input "$input_path")
    elif [[ -n "$output_path" ]]; then
      [[ "$output_path" == /* ]] || output_path="$ROOT/$output_path"
      run_arguments=(--output "$output_path")
    fi
    timeout --foreground --kill-after=5 120 "$binary" "${run_arguments[@]}"
  done
done
printf 'RUN_EXAMPLES_OK\n'
