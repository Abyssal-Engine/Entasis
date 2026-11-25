#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/build/scripts/linux/odin_build.sh"
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/examples/scripts/linux/example_packages.sh"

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
while (($# > 0)); do
  case "$1" in
    --category)
      ((category_count += 1))
      ((category_count == 1)) || fail_usage "--category may be supplied only once"
      (($# >= 2)) && [[ "$2" == api || "$2" == showcase ]] || fail_usage "--category requires api|showcase"
      category="$2"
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
      (($# >= 2)) || fail_usage "--odin requires a value"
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
    *) fail_usage "unknown option: $1" ;;
  esac
done
if ((odin_count > 0)); then [[ -n "$odin" ]] || fail_usage "--odin requires a non-empty value"; fi
case "$configuration" in
  development|release|all) ;;
  "") fail_usage "--configuration requires a non-empty value" ;;
  *) fail_usage "unknown configuration: $configuration" ;;
esac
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
require_odin "$odin"
configurations=("$configuration")
if [[ "$configuration" == all ]]; then configurations=(development release); fi
source_group=api
artifact_group=examples
if [[ "$category" == showcase ]]; then source_group=showcases; artifact_group=showcases; fi
printf 'EXAMPLE_BUILD_CONFIG configuration=%s category=%s packages=%s\n' "$configuration" "$category" "$(IFS=,; printf '%s' "${packages[*]}")"

build_example() {
  local selected_package="$1"
  local selected_configuration="$2"
  configure_odin_profile "$artifact_group" "$selected_package" "$selected_configuration" "$precision"
  ODIN_PROFILE_ARGUMENTS+=(-define:ENTASIS_PRECISION="$precision")
  printf '[example build] %s configuration=%s executable=%s\n' \
    "$selected_package" "$selected_configuration" "$ODIN_PROFILE_OUTPUT"
  timeout --foreground --kill-after=5 600 "$ODIN_BIN" build "$ROOT/examples/$source_group/$selected_package" \
    -out:"$ODIN_PROFILE_OUTPUT" \
    -collection:entasis="$ROOT/src" \
    -collection:entasis_examples="$ROOT/examples" \
    -target:"$ODIN_TARGET" \
    -microarch:"$ODIN_MICROARCH" \
    "${ODIN_PROFILE_ARGUMENTS[@]}" \
    -vet \
    -warnings-as-errors \
    -thread-count:"$ODIN_THREAD_COUNT" \
    -linker:lld
}

for selected_configuration in "${configurations[@]}"; do
  for selected_package in "${packages[@]}"; do
    build_example "$selected_package" "$selected_configuration"
  done
done
printf 'BUILD_EXAMPLES_OK\n'
