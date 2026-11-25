# C ABI builds on Linux

Run these commands from the root of the [full repository checkout](https://github.com/Abyssal-Engine/Entasis) on Linux or WSL. They build engine libraries from Odin source and are not available inside the prebuilt C SDK. To use an SDK, follow its root README instead

## Requirements

Use the [Linux prerequisites](../BUILDING.md#linux) and [toolchain selection rules](../BUILDING.md#toolchain-selection)

C Build accepts `--library runtime|cooking|all` and `--linkage shared|static|all`. Both default to `all`, preserving the aggregate build. A focused build replaces and verifies only its selected products, and leaves other libraries and profiles unchanged. Use all products before running consumers that link runtime and cooking in both forms

## Build libraries

Release:

```bash
./build_c_abi_linux.sh
```

Development:

```bash
./build_c_abi_linux.sh --configuration development --library runtime --linkage shared
```

| Library | Shared                  | Static                 |
| ------- | ----------------------- | ---------------------- |
| Runtime | `libentasis.so`         | `libentasis.a`         |
| Cooking | `libentasis_cooking.so` | `libentasis_cooking.a` |

Outputs are written to `build/c_abi/linux/<configuration>/`. Success prints `C_ABI_BUILD_OK` after building the selected products and checking generated files. Shared selections also undergo exact exported-symbol checks

## Test C and C++ consumers

After building Release, start with the runtime and cooking smoke consumers:

```bash
./tools/testing/scripts/linux/test_c_abi_consumers.sh --configuration release --compiler clang --scope smoke
```

For all consumer fixtures and direct-Odin comparisons with both Clang and GCC:

```bash
./tools/testing/scripts/linux/test_c_abi_consumers.sh --configuration release --compiler all --scope all
./tools/testing/scripts/linux/verify_c_abi_semantics.sh --configuration release --compiler all --scope all
```

Use `--compiler gcc` or `--compiler clang` for one compiler pair. Use `--configuration development` after building Development libraries

Consumer scopes are `smoke`, `all`, `callbacks`, `triggers-tasks`, `large-worlds`, `compatibility` and `destruction`. `all` compiles each public header and generated layout assertions, then runs C11/C++20 shared/static consumers for the selected precision

Semantic scopes are `all`, `queries`, `custom-shapes`, `custom-tasks`, `custom-constraints`, `extensions`, `large-worlds` and `destruction`. These compare exact C/direct-Odin output, including shared/static query-context variants

Float32 `all` includes destruction asset lifecycle, logical updates, physical replacement, fracture jobs and runtime activation. The `destruction` consumer scope selects only those five C11/C++20 pairs plus include/layout checks, and its semantic scope selects only `destruction_semantic`. Both focused destruction scopes require `--precision float32`. Mixed64 `all` preserves its existing fixtures and excludes these Float32 destruction workflows

`smoke` runs only the runtime C11/C++20 and cooking C11 smoke fixtures. `queries` compares only query output, including caller-owned query contexts

`--scope compatibility --baseline-root <repository-relative-directory>` runs retained shared executables and links retained-header static consumers against current libraries. The baseline must contain matching headers, sources, libraries and executables. `--compatibility-fixtures cumulative` is the default frozen pre-precision inventory of 16 runtime C, eight runtime C++ and six cooking fixtures. `original` selects 11 runtime C, three runtime C++ and two cooking fixtures. Neither historical inventory gains precision or destruction fixtures when `all` expands

Success prints `C_ABI_CONSUMERS_OK` or `C_ABI_SEMANTICS_OK`. Consumer executables and comparison output remain under the matching `build/c_abi/linux/<configuration>/` directory

## Package the SDK

After a successful Release build:

```bash
./tools/distribution/sdk/scripts/linux/package_linux_sdk.sh
```

The default destination is `build/sdk/linux/`. Success prints `LINUX_SDK_OK` and the archive path. Select another directory with `--output-root <path>`. Existing package outputs are rejected
