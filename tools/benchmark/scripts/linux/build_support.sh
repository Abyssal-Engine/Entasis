benchmark_binary() {
  local package="$1"
  local configuration="${2:-release}"
  if [[ "$package" == destruction && "${7:-session}" == lowlevel ]]; then package+="_lowlevel"; fi
  if [[ "$package" == large_world_precision ]]; then
    printf '%s/build/benchmarks/large_world_precision/%s/%s/entasis_large_world_precision' "$ROOT" "$configuration" "${6:-}"
    return
  fi
  if [[ "${5:-float32}" == mixed64 ]]; then
    printf '%s/build/benchmarks/mixed64/%s/entasis_%s' "$ROOT" "$configuration" "$package"
    return
  fi
  if [[ "$package" == contact_islands && "${4:-all}" == common ]]; then package+="_common"; fi
  if [[ "${3:-off}" == on ]]; then
    printf '%s/build/benchmarks/recorded/%s/%s' "$ROOT" "$configuration" "$package"
    return
  fi
  case "$configuration" in
    development) printf '%s/build/benchmarks/development/%s' "$ROOT" "$package" ;;
    release) printf '%s/build/benchmarks/entasis_%s' "$ROOT" "$package" ;;
    *) fail_usage "unknown build configuration: $configuration" ;;
  esac
}

benchmark_reporter_binary() {
  local configuration="$1"
  printf '%s/build/tools/benchmark-report/%s/benchmark_report' "$ROOT" "$configuration"
}

invoke_benchmark_build() {
  local package="$1" output="$2" started
  shift 2
  started="$(date +%s%N)"
  local temporary="$output.building" argument
  local -a arguments=()
  mkdir -p "$(dirname "$output")"
  rm -f "$output" "$temporary"
  for argument in "$@"; do
    if [[ "$argument" == "-out:$output" ]]; then argument="-out:$temporary"; fi
    arguments+=("$argument")
  done
  printf 'BENCHMARK_STAGE stage=build package=%s output=%s\n' "$package" "$output"
  timeout --foreground --kill-after=5 600 "$ODIN_BIN" "${arguments[@]}"
  mv -- "$temporary" "$output"
  printf 'BENCHMARK_BUILT package=%s elapsed_ms=%s\n' "$package" "$(( ( $(date +%s%N) - started ) / 1000000 ))"
}

build_benchmark() {
  local package="$1" configuration="${2:-release}" record="${3:-off}" components="${4:-all}" precision="${5:-float32}" candidate="${6:-}" destruction_api="${7:-session}" output revision
  benchmark_exists "$package" || fail_usage "unknown benchmark package: $package"
  output="$(benchmark_binary "$package" "$configuration" "$record" "$components" "$precision" "$candidate" "$destruction_api")"
  set_odin_profile "$configuration" ODIN_PROFILE_ARGUMENTS
  local -a arguments=(build "$ROOT/benchmarks/$package" "-out:$output"
    "-collection:entasis=$ROOT/src" "-collection:entasis_tools=$ROOT/tools" "-collection:entasis_examples=$ROOT/examples" "-target:$ODIN_TARGET" "-microarch:$ODIN_MICROARCH"
    "${ODIN_PROFILE_ARGUMENTS[@]}" "-define:ENTASIS_PRECISION=$precision")
  if [[ "$package" == destruction ]]; then arguments+=("-define:ENTASIS_DESTRUCTION_API=$destruction_api"); fi
  if [[ "$package" == large_world_precision ]]; then arguments+=("-define:ENTASIS_PRECISION_CANDIDATE=$candidate"); fi
  if [[ "$package" == contact_islands ]]; then arguments+=("-define:ENTASIS_BENCHMARK_COMPONENTS=$components"); fi
  if [[ "$record" == on ]]; then
    revision="$(git -C "$ROOT" rev-parse HEAD)"
    if [[ -n "$(git -C "$ROOT" status --porcelain --untracked-files=normal)" ]]; then revision+="+dirty"; fi
    arguments+=(-define:ENTASIS_BENCHMARK_RECORDING=true
      "-define:ENTASIS_BENCHMARK_SOURCE_REVISION=$revision" "-define:ENTASIS_BENCHMARK_CONFIGURATION=$configuration")
  fi
  arguments+=(-vet -warnings-as-errors "-thread-count:$ODIN_THREAD_COUNT" -linker:lld)
  invoke_benchmark_build "$package" "$output" "${arguments[@]}"
}

build_benchmark_reporter() {
  local configuration="$1" output
  output="$(benchmark_reporter_binary "$configuration")"
  set_odin_profile "$configuration" ODIN_PROFILE_ARGUMENTS
  invoke_benchmark_build benchmark_report "$output" build "$ROOT/tools/benchmark/report" "-out:$output" "-collection:entasis_tools=$ROOT/tools" \
    "-target:$ODIN_TARGET" "-microarch:$ODIN_MICROARCH" "${ODIN_PROFILE_ARGUMENTS[@]}" \
    -vet -warnings-as-errors "-thread-count:$ODIN_THREAD_COUNT" -linker:lld
}
