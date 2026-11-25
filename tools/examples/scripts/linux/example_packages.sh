#!/usr/bin/env bash

example_packages() {
  local category="$1"
  local source_group=api
  if [[ "$category" == showcase ]]; then source_group=showcases; fi
  local path package
  local -a packages=()
  for path in "$ROOT"/examples/"$source_group"/*/main.odin; do
    [[ -f "$path" ]] || continue
    package="${path%/main.odin}"
    package="${package##*/}"
    [[ "$package" =~ ^[a-z][a-z0-9_]*$ ]] || fail_usage "invalid example package path: $path"
    packages+=("$package")
  done
  ((${#packages[@]} > 0)) || fail_usage "no example packages in $ROOT/examples/$source_group"
  printf '%s\n' "${packages[@]}" | LC_ALL=C sort
}

example_exists() {
  local source_group=api
  if [[ "$2" == showcase ]]; then source_group=showcases; fi
  [[ "$1" =~ ^[a-z][a-z0-9_]*$ && -f "$ROOT/examples/$source_group/$1/main.odin" ]]
}

example_binary() {
  local package="$1"
  local configuration="$2"
  local precision="${3:-float32}"
  local artifact_group=examples
  if [[ "$4" == showcase ]]; then artifact_group=showcases; fi
  local profile_path="$configuration"
  if [[ "$precision" == mixed64 ]]; then profile_path+="/mixed64"; fi
  case "$configuration" in
    development|release) printf '%s/build/%s/%s/%s' "$ROOT" "$artifact_group" "$profile_path" "$package" ;;
    *) fail_usage "unknown build configuration: $configuration" ;;
  esac
}
