# Entasis C/C++ SDK

The `c-sdk` provides prebuilt runtime and cooking libraries for C, C++ and other C-interop languages. See [SDK build settings](share/doc/Entasis/BUILDING.md) for requirements, tool selection and installed paths, and the [C and C++ guide](share/doc/Entasis/c/README.md) for API usage

## Start here

Run commands from the extracted SDK root. Both runners use CMake/Ninja in Release mode to build and run C11 and C++20 consumers with shared and static linkage. The four minimal consumers check library versions, World lifecycle and coordinate operations. Float32 packages also run two C destruction consumers, linked only to the runtime library

The SDK contains either float32 or mixed64 libraries. CMake and pkg-config apply the matching compile definitions. For manual compilation, see [profile configuration](share/doc/Entasis/BUILDING.md#profile-configuration)

Output goes to `build/examples/<compiler>/`. Success reports six passing CTest tests per Float32 compiler or four per Mixed64 compiler, followed by `SDK_EXAMPLES_OK`. Each destruction test has a 30-second timeout

### Linux

Install the [Linux prerequisites](share/doc/Entasis/BUILDING.md#linux)

```bash
./tools/distribution/sdk/scripts/linux/run_sdk_examples.sh --compiler clang
```

Use `--compiler gcc` for the installed GCC/G++ pair or `--compiler all` for both

### Windows

Install the [Windows prerequisites](share/doc/Entasis/BUILDING.md#windows)

```powershell
& .\tools\distribution\sdk\scripts\windows\run_sdk_examples.ps1 -Compiler Msvc
```

Use `-Compiler ClangCl` for clang-cl or `-Compiler All` for both. The script loads the Visual Studio x64 environment and copies DLLs beside shared consumers

### Runtime convex cut

The Float32 [`destruction.c`](examples/destruction.c) application loads [`destruction_sample.entd`](examples/destruction_sample.entd), copies its original source hull into a job, cuts it and replaces a dynamic parent with two native convex fragments. It releases input bytes, loaded assets and the job before the fragments complete 120 physics steps. Success prints `DESTRUCTION_SAMPLE_OK` after cleanup, with two finite fragments and total material mass 8

The existing SDK runners above build and run this example automatically. After a Linux Clang build, run it directly from the SDK root with

```bash
./build/examples/clang/entasis_destruction_shared examples/destruction_sample.entd
```

After a Windows MSVC build, use

```powershell
& .\build\examples\msvc\entasis_destruction_shared.exe examples/destruction_sample.entd
```

The static executable accepts the same one-path argument. This bounded example expects the bundled sample, rather than arbitrary assets. The sample was authored by the repository's [`destruction_cook`](https://github.com/Abyssal-Engine/Entasis/blob/main/examples/api/destruction_cook/main.odin) example: eight hierarchy nodes, four bonds and eight prepared hull slots. Source slot 0 is the original mass-8 root, and the C application performs a new runtime cut of that intact root. It does not activate the saved prefractured leaves or cook geometry at startup

For ownership, bounded job stages, cancellation, physical event release and mapped recuts, see the [C destruction guide](share/doc/Entasis/c/DESTRUCTION.md). Mixed64 packages retain immutable/local destruction operations but exclude these physical World example targets

## CMake integration

```cmake
cmake_minimum_required(VERSION 3.20)
project(my_application LANGUAGES C CXX)

find_package(Entasis CONFIG REQUIRED)

add_executable(my_application main.cpp)
target_compile_features(my_application PRIVATE cxx_std_20)
target_link_libraries(my_application PRIVATE Entasis::runtime)
```

The fragment above assumes your application supplies `main.cpp`. From that application's root, configure CMake with the SDK path:

```text
-DEntasis_DIR=<SDK>/lib/cmake/Entasis
```

Available targets:

| Library              | Shared             | Static                    |
| -------------------- | ------------------ | ------------------------- |
| Runtime              | `Entasis::runtime` | `Entasis::runtime_static` |
| Cooking with runtime | `Entasis::cooking` | `Entasis::cooking_static` |

The runtime also includes [destruction](share/doc/Entasis/c/DESTRUCTION.md): prepared assets, logical updates, physical replacement and convex jobs/activation. Physical World bindings require Float32. No additional destruction library is needed

Cooking prepares hulls, meshes and compounds. Its targets include the runtime dependency. Follow the [matching-library and ownership rules](share/doc/Entasis/c/API.md#cooking)

On Windows, copy `$<TARGET_FILE:Entasis::runtime>` beside a shared consumer. A cooking consumer also needs `$<TARGET_FILE:Entasis::cooking>`. The shipped [CMake example](examples/CMakeLists.txt) shows both shared and static linkage to these libraries. [minimal.c](examples/minimal.c) and [minimal.cpp](examples/minimal.cpp) contain the version and world-lifecycle checks

Stable packages satisfy equal or older requests within the same major version. `EXACT` requires numeric equality. Prerelease packages support only the unversioned lookup shown above

## pkg-config on Linux

Add `<SDK>/lib/pkgconfig` to `PKG_CONFIG_PATH`

```bash
pkg-config --cflags --libs entasis
pkg-config --cflags --libs entasis-cooking
```

For static linking, add `--static` and replace `-lentasis_cooking` and `-lentasis` with absolute paths to `libentasis_cooking.a` and `libentasis.a`, in that order. `--static` supplies private system-library flags and `--allow-multiple-definition` for overlapping support symbols. It does not force archive selection. The CMake static targets handle these requirements automatically

## Rebuild the engine

The SDK runners build consumer applications, not engine libraries. Rebuilding the C ABI requires the [full repository](https://github.com/Abyssal-Engine/Entasis). The included [Linux](share/doc/Entasis/c/BUILDING-LINUX.md) and [Windows](share/doc/Entasis/c/BUILDING-WINDOWS.md) source-build guides describe commands to run from that checkout, not from this SDK

## License

Licensing and attribution are in [LICENSE](share/licenses/Entasis/LICENSE) and [NOTICE](share/licenses/Entasis/NOTICE)
