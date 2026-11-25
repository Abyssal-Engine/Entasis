# Sphere slicing

Build and run from the repository root. See the [physics viewer manual](../../../tools/physics/viewer/README.md#examples) for prerequisites and shared controls

## Slice Lab

Slice Lab opens a live, full-window cutting demo with nine colored sphere-shaped convex hulls. The hulls are cooked at startup. Hold the left mouse button and swipe from outside a sphere, through its visible outline and back outside. The cut is submitted as you exit, without waiting for release. Off-center crossings can remove small slices. Each successful cut generates two closed rigid pieces and replaces the source physics body. The pale faces are the actual generated cut surfaces. Surviving pieces retain their original exterior colors and previous cut-face ancestry

A fading trail shows the recent swipe path. The cut follows the sampled path as connected surface sections, including curved crossings. Fast swipes can cross an entire piece between pointer samples. Each completed crossing selects one existing piece, and newly created fragments require a fresh crossing before they can be cut again

Curved crossings must keep progressing along some direction in the camera view. Rotated arcs are supported. Paths that double back without such a direction, pass behind the camera or require extra cuts beyond their endpoints are rejected. They are never replaced with an entry-to-exit straight cut. Curved pieces retain closed triangle mesh collision shapes, so a concave cut is preserved in physics

Collision cooking can simplify sub-resolution proxy edges while preserving closed topology and face orientation. The maximum accumulated displacement is approximately 0.000316 scene units. The visible mesh retains the sampled cut, exterior attributes and original material coordinates

The scene uses zero gravity so the pieces remain easy to inspect. Small separation impulses and spin represent the demonstration's blade response. Demo cut slices successive rows and columns through the same runtime API as a mouse stroke. A cut resumes playback. Space pauses the scene, Reset or R rebuilds the intact spheres, and the speed selector offers slow motion. Alt+left drag orbits the camera, right drag looks, and F fits the surviving pieces

The scene processes at most one target per physics tick. Completed crossings wait with their original target and root-space ray path while a previous cut finishes, and can finish after release. Target movement during that wait changes piece placement while preserving the completed section. Moving the camera, resizing, losing focus or using interface controls cancels unfinished crossings. Interactive playback continues with growing storage. Successful cuts remain subject to native geometry validity and available resources. Ambiguous or non-splitting targets retain their current bodies

Moving targets use the shape visible when the pointer exits. The retained screen stroke is clipped again against that pose, and its first complete crossing is simplified within one captured-viewport pixel while keeping the clipped endpoints and sample order. Larger reversals, loops and self-intersections outside the supported graph domain can decline locally. Continue holding to cut another eligible target after a declined crossing

```powershell
./tools/physics/scripts/windows/build_physics_viewer.ps1 -Configuration release
./tools/physics/scripts/windows/run_physics_viewer.ps1 -Configuration release -Scenario example/destruction_slice
```

```sh
./tools/physics/scripts/linux/build_physics_viewer.sh --configuration release
./tools/physics/scripts/linux/run_physics_viewer.sh --configuration release --scenario example/destruction_slice
```

```sh
./tools/physics/scripts/linux/build_physics_capture.sh --configuration release --output-directory build/physics-capture/linux/release/slice-lab
./tools/physics/scripts/linux/capture_physics_scene.sh --build-directory build/physics-capture/linux/release/slice-lab --scenario example/destruction_slice --frames 540 --output build/physics-capture/linux/release/slice-lab/automated.epr --timeout-seconds 120
./tools/physics/scripts/linux/run_physics_viewer.sh --configuration release --replay build/physics-capture/linux/release/slice-lab/automated.epr
```

The build output directory and recording must be fresh, and the recording's parent directory must exist. On Windows, use the matching `tools/physics/scripts/windows` PowerShell owners and native named arguments. User-authored recipes remain supported through the viewer's `--recipe` or `-Recipe` option. A live automated session executes new native cuts every time it resets. A replay reads the recorded geometry and poses, with a seek slider, speed, reset and looping, without stepping physics

The headless `destruction_slice` example exercises deterministic runtime cuts and recuts. This scene demonstrates convex rigid-body cutting, without soft deformation or arbitrary visual mesh slicing

## Sphere slicing comparison

**Sphere Slicing: Mesh** and **Sphere Slicing: Convex Compound** start with the same nine colored spheres and share Slice Lab's held-swipe and Demo cut controls. Curved cuts use the same visible surfaces and contrasting closed caps in both scenes. Each cut side stays one body, with geometry and surface groups carried through later cuts

Mesh uses a triangle collider for curved descendants. Convex Compound uses one convex hull for a single cell or a Big_Compound for multiple convex cells, preserving the gap where the cut bends inward. Select either scene in Examples or run it by its existing scenario ID

```bash
./tools/physics/scripts/linux/run_physics_viewer.sh --configuration release --scenario example/destruction_slice_fruits_mesh
./tools/physics/scripts/linux/run_physics_viewer.sh --configuration release --scenario example/destruction_slice_fruits_convex_compound
```

On Windows, use the native `run_physics_viewer.ps1` owner with `-Configuration Release -Scenario ID`
