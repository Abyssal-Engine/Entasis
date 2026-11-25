# API examples and showcases

The 38 API demonstrations are complete executables under `examples/api`. The full checkout also has six playable showcase packages under `examples/showcases`. The example runner builds the selected package before running it and defaults to `--category api` (`-Category Api` on Windows). Each program has a 120-second execution limit. Timeouts suppress `RUN_EXAMPLES_OK` and return status 124, or status 137 on Linux if forced termination is needed

From the full checkout or extracted Odin package root, after installing the [platform prerequisites](../BUILDING.md#requirements), run one example:

```sh
# Linux
./tools/examples/scripts/linux/run_examples.sh --package falling_box --configuration development
```

```powershell
# Windows PowerShell 7
& .\tools\examples\scripts\windows\run_examples.ps1 -Package falling_box -Configuration Development
```

The executable is written under `build/examples/development/`. The falling box prints its settled height near `0.5`, followed by `RUN_EXAMPLES_OK`. Replace `falling_box` with any package name below

Start in each package's `main.odin`. Most examples keep their setup, simulation steps, checks and cleanup in an adjacent `case.odin`. For interactive inspection in the full checkout, use the [physics viewer](https://github.com/Abyssal-Engine/Entasis/blob/main/tools/physics/viewer/README.md#examples). Native API execution needs neither the viewer nor its graphics/compression dependencies

## Create and update a world

| Example                                                                        | Task                                                     |
| ------------------------------------------------------------------------------ | -------------------------------------------------------- |
| [`minimal_world`](../../examples/api/minimal_world/main.odin)             | World initialization, one step, and teardown             |
| [`falling_box`](../../examples/api/falling_box/main.odin)                 | Separate floor and box shapes, a falling body and its final position |
| [`box_pile_batch`](../../examples/api/box_pile_batch/main.odin)           | Bulk body creation in input order                        |
| [`bulk_body_update`](../../examples/api/bulk_body_update/main.odin)       | Dense active-body iteration and direct motion updates    |
| [`external_dispatcher`](../../examples/api/external_dispatcher/main.odin) | External blocking dispatcher integration                 |
| [`fixed_step_loop`](../../examples/api/fixed_step_loop/main.odin)         | Frame-time accumulation and interpolation alpha          |
| [`large_world_precision`](../../examples/api/large_world_precision/main.odin) | Shift the simulation origin and check application coordinates in Float32 or Mixed64 |

## Contacts, filtering and queries

| Example                                                                                  | Task                                                                                                      |
| ---------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| [`materials_and_filtering`](../../examples/api/materials_and_filtering/main.odin)   | Collision layers, material tables, and built-in narrow policy                                             |
| [`ray_queries`](../../examples/api/ray_queries/main.odin)                           | Any, closest, and all-hit rays                                                                            |
| [`sweep_queries`](../../examples/api/sweep_queries/main.odin)                       | Registered-shape sweep against world collidables                                                          |
| [`overlap_and_events`](../../examples/api/overlap_and_events/main.odin)             | Overlap collection and tracked contact events                                                             |
| [`sleep_and_awaken`](../../examples/api/sleep_and_awaken/main.odin)                 | Automatic sleep and explicit island awakening                                                             |
| [`continuous_collision`](../../examples/api/continuous_collision/main.odin)         | Fast projectile against a thin wall: continuous versus discrete collision, with a positive contact margin |
| [`batched_queries`](../../examples/api/batched_queries/main.odin)                   | Heterogeneous rays and volume queries in one input order                                                  |
| [`impulses_solver_contacts`](../../examples/api/impulses_solver_contacts/main.odin) | Body impulses, contact events, and accumulated solver impulse inspection                                  |
| [`direct_collision_queries`](../../examples/api/direct_collision_queries/main.odin) | Direct registered-shape pair tests and world sweeps                                                       |
| [`triggers`](../../examples/api/triggers/main.odin)                                 | Whole-collidable sensors, nested mixed solid/sensor parts and combined contact/part event delivery        |

## Body motion and constraint recipes

| Example                                                                          | Task                                                                       |
| -------------------------------------------------------------------------------- | -------------------------------------------------------------------------- |
| [`kinematic_platform`](../../examples/api/kinematic_platform/main.odin)     | Kinematic motion driving a dynamic body                                    |
| [`constraints`](../../examples/api/constraints/main.odin)                   | A basic two-body constraint                                                |
| [`substepping`](../../examples/api/substepping/main.odin)                   | Multiple solver substeps per world step                                    |
| [`per_body_gravity`](../../examples/api/per_body_gravity/main.odin)         | Dense gravity data gathered by body handle                                 |
| [`character_controller`](../../examples/api/character_controller/main.odin) | Capsule ground probe and swept horizontal movement against static geometry |
| [`vehicle`](../../examples/api/vehicle/main.odin)                           | Wheel bodies, servos, hinges, motors, layers, and materials                |
| [`cloth`](../../examples/api/cloth/main.odin)                               | A constraint grid using shapeless bodies                                   |
| [`rope`](../../examples/api/rope/main.odin)                                 | Distance and twist constraints with enumeration                            |
| [`ragdoll`](../../examples/api/ragdoll/main.odin)                           | Articulated bodies, self-filtering, and constraint inspection              |
| [`planetary_gravity`](../../examples/api/planetary_gravity/main.odin)       | Inverse-square radial gravity policy                                       |
| [`gyroscope`](../../examples/api/gyroscope/main.odin)                       | Angular integration mode selection                                         |
| [`tank_controller`](../../examples/api/tank_controller/main.odin)           | Tracked vehicle constraints, collision layers, and material policy         |

`character_controller` is a small application recipe: it probes the ground, sweeps a kinematic capsule toward a wall and applies the permitted pose change. It does not supply a production character-controller API, stair climbing, sliding or dynamic support handling. Vehicle, tank, cloth, rope and ragdoll examples likewise assemble bodies and constraints in application code

## Shapes and asset preparation

| Example                                                                      | Task                                                     |
| ---------------------------------------------------------------------------- | -------------------------------------------------------- |
| [`compounds`](../../examples/api/compounds/main.odin)                   | Dynamic compounds and big compounds                      |
| [`convex_hulls`](../../examples/api/convex_hulls/main.odin)             | Convex hull creation and registered inertia              |
| [`meshes`](../../examples/api/meshes/main.odin)                         | Static mesh collision and ray access                     |
| [`custom_shape`](../../examples/api/custom_shape/main.odin)             | Custom convex shape registration and collision routing   |
| [`background_cooking`](../../examples/api/background_cooking/main.odin) | Cooking on an application worker and owner-thread import |

## Custom constraints and inspection

| Example                                                                                      | Task                                                     |
| -------------------------------------------------------------------------------------------- | -------------------------------------------------------- |
| [`custom_constraint`](../../examples/api/custom_constraint/main.odin)                   | Custom constraint registration and wide kernel callbacks |
| [`profiling_and_state_export`](../../examples/api/profiling_and_state_export/main.odin) | Per-stage profile snapshot and pointer-free state reads  |

## Build and run

Follow [Linux builds](BUILDING-LINUX.md#build-examples) or [Windows builds](BUILDING-WINDOWS.md#build-examples) for the package and configuration options. Use the [online full-repository benchmark guide](https://github.com/Abyssal-Engine/Entasis/blob/main/BENCHMARK.md) for performance measurements

<a id="features-documented-in-the-reference"></a>

For APIs without a standalone example, use the [domain reference map](../README.md#api-reference)


## Prepare and activate destruction

| Example | Task |
| --- | --- |
| [`destruction_cook`](../../examples/api/destruction_cook/main.odin) | Cook explicit-plane recipes and optionally write an immutable bundle |
| [`destruction_prefractured`](../../examples/api/destruction_prefractured/main.odin) | Damage authored chunks, replace bodies and optionally load a saved bundle |

Both API packages use Float32 and explicit `All_Owned` destination owners. Run the [cook/load roundtrip](DESTRUCTION.md#cook-save-and-load) through the same example runner using `--output PATH` for the explicit cooker or `--input PATH` for the explicit loader. Relative paths resolve against the source root. The loaded path frees input bytes before replacement and executes 240 steps

## Full-checkout showcases

[Slice Lab](https://github.com/Abyssal-Engine/Entasis/tree/main/examples/showcases/destruction_slice) and [Citadel Fall](https://github.com/Abyssal-Engine/Entasis/tree/main/examples/showcases/destruction_citadel) support manual visual inspection and bounded headless execution. They are excluded from the Odin source archive. In the full checkout, select them through the same native runner:

```sh
./tools/examples/scripts/linux/run_examples.sh --category showcase --package destruction_slice --configuration development
```

```powershell
& .\tools\examples\scripts\windows\run_examples.ps1 -Category Showcase -Package destruction_slice -Configuration Development
```

Use `destruction_citadel` for Citadel Fall. All showcases require Float32. Their headless programs are automation paths without a benchmark score

Slice Lab appears in the full checkout's physics viewer as `example/destruction_slice`. Hold the left mouse button and swipe to cut a sphere or recut a piece. Demo cut runs a prepared stroke. The zero-gravity scene highlights cut faces, and the overlay shows physics step times and solver settings in Live and Demo

Straight cuts on convex hulls use `destruction.session_submit_cut`. In the default Mesh mode, curved strokes and recuts of mesh pieces use Slice Lab's own `mesh_cut` package to split triangles, then `cooking.cook_mesh` to prepare the collision meshes. See the [Slice Lab controls](https://github.com/Abyssal-Engine/Entasis/blob/main/tools/physics/viewer/README.md#slice-lab)

**Sphere Slicing: Mesh** and **Sphere Slicing: Convex Compound** present the same spheres and cut surfaces. Curved descendants use triangle Mesh collision in the first scene and convex hulls or compounds of convex cells in the second. Both routes support repeated cuts and Reset. Their existing recipe IDs are `example/destruction_slice_fruits_mesh` and `example/destruction_slice_fruits_convex_compound`

Citadel Fall also appears in the full checkout's physics viewer as `example/destruction_citadel`, with a full-window presentation, Play/Pause, Reset, speed and Cinematic/Free camera controls. Its original hull cooking and 120 settling steps happen during startup, and every later cut generates geometry during playback. It uses no offline prefractured asset. Its headless runner prints the actual impact, runtime-cut, damaged-root and remaining-leaf counts. The viewer and capture tools remain optional full-checkout tools


The destruction showcases omit the external dispatcher at one worker. At two or more workers they share one native dispatcher between World stepping and the destruction Session, with the two phases joined. The Session owns fracture jobs, replacement maps, retained geometry and change acknowledgement. The examples own target selection, damage policy, scene records and interaction. [Session workflow](DESTRUCTION.md#session-workflow)

## Renderer selection

The full-checkout viewer accepts `--renderer instanced|indirect`, defaulting to instanced. The indirect path uses compute-driven visibility and indirect draw commands. Admission checks the actual OpenGL context, required entry points, buffer/workgroup limits and shader compilation. It requires OpenGL 4.3 or the complete supported extension set, and an unsupported request reports failure explicitly

A GPU vendor name does not establish support. On a multi-GPU machine, use the device reported by `VIEWER_RENDERER` to confirm which context the process actually received. Enabling an NVIDIA GPU alone does not prove capability or a speedup. CPU Session execution and GPU rendering are separate measurements. These graphics requirements apply to the optional viewer, not headless example execution

### Destruction showcases

Four independent scenes cook collision shapes at startup through the native hull and compound APIs. Watchtower Bridge spans a rocky gorge. The courtyard, rail-mounted breaker and fortress vault expose new stone faces as their native colliders change

| Package | Viewer selection | Interaction |
| --- | --- | --- |
| `destruction_connectivity` | Connectivity (Watchtower Bridge in the scene HUD) | Launch balls at supported masonry. Local fracture can undermine a pier and falling sections can fracture again on impact |
| `destruction_blast_cover` | Blast and Cover | Place and detonate a charge to compare two entrances across a masonry wing wall. A wider opening changes which material the next blast reaches |
| `destruction_moving_front` | Moving Destruction Front | Drive the breaker along the rail to undercut masonry. Hold stops the carriage while released stone keeps moving |
| `destruction_precision_breach` | Precision Breaching | Pick masonry to deepen a crater and widen its rim. Launch the inspection ball to test clearance |

The live viewer's **Clear Settled Rubble** action removes eligible sleeping pieces and reports the count and mass removed. Local precision limits and finite memory can decline an individual action. The scenes have no lifetime fracture quota

Select any package through the same native showcase runner. For example:

```sh
./tools/examples/scripts/linux/run_examples.sh --category showcase --package destruction_connectivity --configuration development
```

```powershell
& .\tools\examples\scripts\windows\run_examples.ps1 -Category Showcase -Package destruction_connectivity -Configuration Development
```

These finite programs report their real native outcome and require Float32. They do not produce a performance score

Watchtower Bridge has two inner piers holding the center span. Click the scene to launch a ball. Break the bearing at the base of either pier and watch the center masonry fall in sections. The surviving pier can hold a short end of the deck. The outer arches, deck, parapets and both towers are also breakable. Solid impacts can loosen mortar, and sufficiently hard hits can split eligible pieces at runtime. The authored masonry relief moves with each piece, and cuts expose the cooked convex fracture faces. Loose masonry can damage other stonework as it falls onto the fixed bed and banks. The standalone program and viewer Demo launch balls through the same native action as Live mouse input. The bridge uses project-authored masonry and shares Citadel's stylized lighting and stone shading
