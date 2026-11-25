# Destruction workloads

The destruction benchmark measures evolving World scenes and fixed workloads for geometry, fracture jobs, replacement and Session scheduling. Build the Float32 producer, then select a scene with Run

```sh
./tools/benchmark/scripts/linux/build_benchmarks.sh --package destruction --configuration release --precision float32
./tools/benchmark/scripts/linux/run_benchmark.sh --package destruction --configuration release --precision float32 --scene runtime64 --runs 1 --workers 1
```

```powershell
& .\tools\benchmark\scripts\windows\build_benchmarks.ps1 -Package destruction -Configuration Release -Precision Float32
& .\tools\benchmark\scripts\windows\run_benchmark.ps1 -Package destruction -Configuration Release -Precision Float32 -Scene runtime64 -Runs 1 -Workers "1"
```

The default scene, `all`, selects the evolving World scenes. Fixed controls and their aliases require explicit selection and exactly five runs, including unpaired runs. Run rejects other counts before preparing outputs or launching a producer. Historical and unpaired evolving scenes retain arbitrary positive run counts. All scenes require Float32. The `mixed64` scene is a 64-body fixture

## Evolving World scenes

| Scene | Initial/final bodies | Work |
| --- | ---: | --- |
| undamaged16 | 1/1 | Sixteen authored cube chunks, no damage |
| undamaged64 | 1/1 | Sixty-four authored cube chunks, no damage |
| single64 | 1/2 | Break one middle bond |
| burst64 | 1/64 | Break all 63 bonds once |
| fixed64 | 1/57 | Keep one anchored eight-child row connected |
| deferred64 | 1/64 | Deny admission on four owner frames, then publish |
| runtime64 | 16/64 | Three sequential cuts per source, including moving recuts |
| runtime256 | 64/256 | Three sequential cuts per source |
| compound_unused | 16/16 | Cube compound pile without destruction metadata |
| compound_idle | 16/16 | Identical pile with unused prepared metadata |
| burst256 | 1/256 | One complete 256-piece authored replacement |
| mixed64 | 1/64 | Distinct 8-64-vertex prisms, including eight thin pieces |
| independent64 | 4/64 | Four independently owned assets and replacements |

Scenes preserve 32 pre-event steps and 1,024 aftermath steps, with 1/60-second stepping and the native solver settings. Deferred64 additionally steps its intact parent during four denied frames. Runtime scenes advance moved parents between recuts. Original source registrations, mapped fragment shapes and retired event ownership remain distinct

World-step timing excludes construction and physical observation. The `physics_p50_ns`, `physics_p95_ns`, `physics_p99_ns` and `physics_max_ns` columns cover aftermath steps only. Physics phase totals include every measured step, including pre-event, deferred and moving-recut steps. `frame_max_ns` is the maximum physics-plus-transaction cost across all measured step kinds, rather than a GUI or full application frame duration. The companion `.frames.tsv` retains individual timing and memory-replay rows with their actual step kind. Phase metrics report their own actual boundaries: for example Geometry includes cloud generation/cooking/inspection and Prepare includes the complete public activation preparation. Transaction frame totals can include readback. Overlapping timers must not be summed into another elapsed-cost claim

A separate memory replay retains allocator and backing observations. Physical checks cover finite native states, population/material mass and inherited mass/motion at ownership boundaries. Representative replacements use an independent f64 tensor/rotation oracle. The maximum normalized conservation residual uses the existing 5e-4 threshold, rather than a universal percentage across different physical units

Scene timings include trajectory-dependent work. Once-only paired `runtime64` and `mixed64` runs require exactly one process per arm and report physical/work observations and raw timing diagnostics. They do not enter gain, bootstrap, ranking or repeatability claims. Penetration magnitudes/contact coverage remain unassessed wherever the fixture does not measure them

## Fixed production controls

| Scene | Timed production API | Native unit | Recipe |
| --- | --- | --- | --- |
| geometry_fixed | `cooking.cook_hull` | ms/hull | Exact 64-cloud Mixed_Thin recipe |
| job_cook_fixed | Final `fracture_job_advance(job, 1)` from Clipped to Ready | ms/cut | Exact 64 runtime prisms, mass 4, x-plane offset 0.137 |
| prepare_fixed | `runtime_cut_prepare` | ms/preparation | The same retained Ready publications and deterministic parents |

Point/plane packing aliases are `packing_geometry_fixed` and `packing_job_cook_fixed`. Inertia aliases are `inertia_job_cook_fixed` and `inertia_prepare_fixed`. Aliases preserve their explicit scene identity while selecting the same declared base recipe and timer

Each process executes four warmup passes and 32 measured passes over 64 total global groups, giving 2,048 production calls. Worker ranges are `[64*w/workers, 64*(w+1)/workers)`. The timer contains dispatch/join and only the declared API batch. It does not multiply global work by the worker count

Geometry construction and reservations precede timing. Geometry outputs are validated and destroyed after join. Job preparation and the first three single-operation advances occur outside the cook timer. Each job retains 256-point, 128-face, 2,048-index, depth-two, two-fragment and 1-MiB working/output bounds, with per-worker job/storage credits based on its actual group count

Preparation retains cooked/collected jobs and uses one independent idle `All_Owned` World with physics worker count one per benchmark worker. Metadata contexts are separate from job contexts. Each pass starts with Empty cuts, prepares two fragments, verifies unchanged parents and then discards cuts outside timing. No World commit or step occurs

Every pass observes successful allocator requests, pool backing, live assets, job credits and cleanup state outside timing. Warmed requests/backing must not grow. Geometry validates topology, volume and padded logical data. Job/prepare validation checks mass and COM, all six inertia components against an independent f64 analytic prism oracle and inherited rigid motion. Digests fold complete logical geometry and physical data in global group order

Fixed-domain reports require five samples per arm. Normalize each process's `domain_elapsed_ms` by its admitted 2,048 calls before averaging. Headline Gain % uses the arithmetic means: `100*(baseline_mean-candidate_mean)/baseline_mean`, with positive values better. Paired median gains/bootstrap intervals remain separate supporting statistics. Neither passing physical checks nor a positive interval accepts an optimization

## Behavioral fixtures

Select `fixed_geometry_control_preserves_outputs_and_storage`, `fixed_job_cook_control_preserves_outputs_and_storage` or `fixed_prepare_control_preserves_outputs_and_storage` to check a fixed workload. Each test runs one untimed pass with 1, 2, 4 and 8 workers, validates the outputs and compares ordered digests across worker counts. Other tests cover command-line arguments, scene aliases and evolving Worlds

The original World cases retain their shortened behavioral runs, allocation-failure cleanup, complete publication, once-only damage and moved-parent recut checks. They do not establish allocation-free World stepping, minimum-ISA hardware qualification or cross-worker bitwise World determinism

Use the `destruction-benchmark` test scope on [Linux](../../tools/testing/scripts/linux/test.sh) or [Windows](../../tools/testing/scripts/windows/test.ps1)

## Session scheduling and lifecycle controls

`batch_fixed` and `lifecycle_fixed` prescribe the same 64 independently cooked mixed/thin convex clouds, source motions and plane (`normal = {1,0,0}`, offset `0.137`). Four disposable warmup passes precede 32 measured passes. Each process completes 2,048 replacements and creates 4,096 bodies. Every pass retires all generated bodies before source reset

`batch_fixed` runs the Session scheduler in `caller` or `mailbox` mode. Its timer encloses `session_execute`, including dispatch, four production job phases and join. Ordered collection, physical replacement, input copies, validation and retirement remain outside that timer

`lifecycle_fixed` sums the time for cut admission and input snapshots, execution, ordered collection and physical replacement, and retirement of events, bodies and geometry. Build sets `ENTASIS_DESTRUCTION_API` to the selected API. The `lowlevel` build uses the job, cut, map and output APIs directly and needs no Session symbols. Both APIs use Caller execution, the same weighted job assignment and identical source/reset history. Stage boundaries differ because the APIs own different portions of collection and retirement. Compare the complete lifecycle sum for Session overhead relative to this minimal low-level consumer

Both arms perform the same physical replacements. Session also manages stable identities, face ancestry, body routing and the lifetime of borrowed changes. The minimal low-level consumer omits the original Slice caller's face ancestry and stable-node bookkeeping. Neither control measures the full Slice/Citadel application migration

Source cooking, World creation, dispatcher creation and source re-registration/reset are outside the timer. Session reserves identity storage for all passes before measurement and keeps that capacity until teardown. Each source registration receives a fresh object ID. Once the benchmark acknowledges the changes and unregisters both children of a cut, Session releases their generated hulls. The same pinned Odin mutex-protected tracking allocator observes both arms, so timings include its cost when production code allocates. Allocation observations count actual allocations. Growth measures the positive change in live bytes across each timed stage. CSV `peak_bytes` is tracked allocation high-water, `retained_bytes` is the final measured pass's retained bytes, and `final_bytes` must be zero after all owners are destroyed. Dispatcher OS resources and tracking-allocator internal map storage are outside those byte counters

Every pass validates ordered publications, two children per successful cut, source mass/center, all six inertia terms, rigid velocity inheritance, generated hull validity and a deterministic digest of geometry and body state. Setup/reset and validation durations are separately reported. The reporter requires identical work/digest within and across arms and records API/execution, allocations, memory and errors. Scheduling reports `ms/cut` and lifecycle reports `ms/cycle`. Timing comparisons use exactly five process samples per arm

| Selection | Linux | Windows PowerShell |
| --- | --- | --- |
| API to build, or candidate API for a `lifecycle_fixed` run | `--destruction-api` | `-DestructionApi` |
| Execution mode for a `batch_fixed` run | `--destruction-execution` | `-DestructionExecution` |
| Baseline API for a paired `lifecycle_fixed` run | `--baseline-destruction-api` | `-BaselineDestructionApi` |
| Existing absolute path to the prepared baseline | `--baseline-root` | `-BaselineRoot` |

Build defaults to `session`. A `lowlevel` Release build produces `entasis_destruction_lowlevel` on Linux and `entasis_destruction_lowlevel.exe` on Windows. Both controls require five runs, one worker count from 1 to 32, Float32, recording off, an explicit decimal process-affinity mask and a timeout. Run stops at the first failure and caps each process's timeout at the time left in the fifteen-minute run

A paired `batch_fixed` baseline uses `caller` execution. For a paired `lifecycle_fixed` run, supply the baseline root and a `session` candidate with `caller` execution. The baseline API defaults to `lowlevel`, which measures Session overhead against the minimal low-level consumer. Select `session` for the baseline to compare the same lifecycle services. The CSV and report identify both APIs
