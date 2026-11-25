# C and C++ getting started

Entasis supports C11 and C++20 through its runtime and cooking libraries. A default world runs four solver substeps per tick and one velocity iteration per substep

## Run an SDK example

Download the platform `c-sdk` from [Releases](https://github.com/Abyssal-Engine/Entasis/releases) and extract it. Install the [platform prerequisites](../BUILDING.md#requirements), then run from the extracted SDK root:

```sh
# Linux
./tools/distribution/sdk/scripts/linux/run_sdk_examples.sh --compiler clang
```

```powershell
# Windows PowerShell 7
& .\tools\distribution\sdk\scripts\windows\run_sdk_examples.ps1 -Compiler Msvc
```

The runner builds consumers under `build/examples/<compiler>/`. Four base consumers cover C11 and C++20 with shared and static linkage. They check versions, initialize and destroy a world, and link both runtime and cooking libraries without cooking geometry. Float32 adds two runtime-only destruction consumers that load the shipped asset and perform a new runtime cut. Success reports six passing CTest tests for Float32 and four for Mixed64

The SDK's root README explains CMake and Linux pkg-config setup. Your application uses `Entasis::runtime` for simulation and `Entasis::cooking` when it also prepares geometry. Use `Entasis::runtime_static` or `Entasis::cooking_static` for static linkage. SDK consumers need a C/C++ compiler, not Odin

## Source build workflow

To build the libraries yourself, obtain the [full checkout](https://github.com/Abyssal-Engine/Entasis) and follow [Linux C ABI builds](BUILDING-LINUX.md) or [Windows C ABI builds](BUILDING-WINDOWS.md). These commands are not included in the prebuilt SDK

Source builds require Odin. The scripts obtain missing declared tools, check generated ABI files, compile shared and static runtime/cooking libraries, and verify exports. Rebuild after source changes before running consumer or semantic tests

Packaging uses the existing Release libraries. It does not rebuild them

## Common tasks

| Task                                                   | Guide                                                                                                         |
| ------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------- |
| Initialize, step and destroy a world                   | [Minimal lifecycle](API.md#minimal-lifecycle)                                                                 |
| Supply memory and external workers                     | [Allocators](API.md#allocators), [world threading](API.md#world-threading)                                    |
| Run concurrent queries                                 | [Read phases and query contexts](API.md#world-threading)                                                      |
| Find witnesses, penetration or a separation correction | [Distance queries and C11 example](API.md#closest-point-distance-and-separation)                              |
| Add sensors and consume events                         | [Trigger colliders](API.md#trigger-colliders)                                                                 |
| Mix solid and sensor parts on one instance             | [Mixed collider parts](API.md#mixed-collider-parts)                                                           |
| Inspect joint reactions and break overloaded joints    | [Breakable joints](API.md#breakable-joints), [combined fixed stepping](API.md#combined-fixed-step-delivery)    |
| Add bounce, forces, targets or axis locks              | [Restitution](API.md#restitution-bounciness), [body controls](API.md#optional-body-controls)                  |
| Register application-defined physics                   | [Shapes and collision tasks](API.md#custom-shape-payload-callbacks), [constraints](API.md#custom-constraints) |
| Load and activate destruction assets | [Destruction lifetimes and workflow](DESTRUCTION.md) |
| Prepare and import geometry                            | [Cooking ownership](API.md#cooking)                                                                           |

Read [opaque owner lifetimes](API.md#opaque-owner-handles) and [callback rules](API.md#callback-boundary) before retaining handles or passing application data into the library

Use the [header and reference map](API.md#headers-and-references) for exact declarations, fields, return values and failure behavior
