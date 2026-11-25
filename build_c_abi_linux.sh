#!/usr/bin/env bash
set -euo pipefail
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/tools/build/scripts/linux/odin_build.sh"
configuration="release" odin="" precision="float32" library="all" linkage="all"
declare -A seen=()
while (($#)); do
  option="$1"
  case "$option" in --configuration|--odin|--precision|--library|--linkage) ;; *) fail_usage "unknown option: $option" ;; esac
  [[ -z "${seen[$option]:-}" ]] || fail_usage "repeated option: $option"
  seen[$option]=1
  (($# >= 2)) && [[ -n "$2" && "$2" != --* ]] || fail_usage "$option requires a value"
  case "$option" in
    --configuration) configuration="$2" ;;
    --odin) odin="$2" ;;
    --precision) precision="$2" ;;
    --library) library="$2" ;;
    --linkage) linkage="$2" ;;
  esac
  shift 2
done
case "$configuration" in development|release) ;; *) fail_usage "--configuration must be development or release" ;; esac
case "$precision" in float32|mixed64) ;; *) fail_usage "--precision must be float32 or mixed64" ;; esac
case "$library" in runtime|cooking|all) ;; *) fail_usage "--library must be runtime, cooking or all" ;; esac
case "$linkage" in shared|static|all) ;; *) fail_usage "--linkage must be shared, static or all" ;; esac
require_odin "$odin"
cd "$ROOT"
"$ROOT/tools/abi/scripts/linux/generate_abi.sh" --mode check --odin "$ODIN_BIN"
BUILD_DIR="$ROOT/build/c_abi/linux/$configuration"
if [[ "$precision" == mixed64 ]]; then BUILD_DIR+="/mixed64"; fi
mkdir -p "$BUILD_DIR"
profile=()
set_odin_profile "$configuration" profile
common=(-define:ENTASIS_PRECISION="$precision" -collection:entasis="$ROOT/src" -target:"$ODIN_TARGET" -microarch:"$ODIN_MICROARCH" -no-entry-point -thread-count:"$ODIN_THREAD_COUNT" -vet -warnings-as-errors)
printf 'C_ABI_BUILD_PROFILE configuration=%s precision=%s library=%s linkage=%s root=%s target=%s microarch=%s\n' "$configuration" "$precision" "$library" "$linkage" "$BUILD_DIR" "$ODIN_TARGET" "$ODIN_MICROARCH"
export_directory="$ROOT/generated/abi"
if [[ "$precision" == mixed64 ]]; then export_directory+="/mixed64"; fi
libraries=(runtime cooking)
if [[ "$library" != all ]]; then libraries=("$library"); fi
for selected in "${libraries[@]}"; do
  name=entasis package="$ROOT/src/bindings/c"
  if [[ "$selected" == cooking ]]; then name=entasis_cooking package="$ROOT/src/bindings/c/cooking"; fi
  if [[ "$linkage" != static ]]; then
    printf 'C_ABI_BUILD_ARTIFACT library=%s linkage=shared path=%s/lib%s.so\n' "$selected" "$BUILD_DIR" "$name"
    rm -f "$BUILD_DIR/lib$name.so" "$BUILD_DIR/lib$name.so.o"
    "$ODIN_BIN" build "$package" "${common[@]}" "${profile[@]}" -build-mode:dll -linker:lld -out:"$BUILD_DIR/lib$name.so" "-extra-linker-flags:-Wl,--version-script=$export_directory/$name.map"
    "$ODIN_BIN" run "$ROOT/tools/abi/verify_exports" -target:"$ODIN_TARGET" -microarch:"$ODIN_MICROARCH" -linker:lld -vet -warnings-as-errors -- --precision "$precision" "$selected" "$BUILD_DIR/lib$name.so"
  fi
  if [[ "$linkage" != shared ]]; then
    printf 'C_ABI_BUILD_ARTIFACT library=%s linkage=static path=%s/lib%s.a\n' "$selected" "$BUILD_DIR" "$name"
    rm -f "$BUILD_DIR/lib$name.a" "$BUILD_DIR/lib$name.a.o"
    "$ODIN_BIN" build "$package" "${common[@]}" "${profile[@]}" -build-mode:lib -out:"$BUILD_DIR/lib$name.a"
  fi
done
printf 'C_ABI_BUILD_OK configuration=%s precision=%s library=%s linkage=%s root=%s\n' "$configuration" "$precision" "$library" "$linkage" "$BUILD_DIR"
