# Physics viewer

A small Odin application for live examples, saved benchmark results and recording playback, using raylib/raygui and [DejaVu Sans](../../physics_viewer/assets/DejaVuSans-LICENSE.txt)

The viewer is optional and must be built from the full repository checkout. The C SDK and Odin source archives do not include its sources, commands or binaries

## Build and open

Install the [optional visual prerequisites](../../../docs/BUILDING.md#optional-visual-tools), then run from the repository root

```powershell
./tools/physics/scripts/windows/build_physics_viewer.ps1 -Configuration development
./tools/physics/scripts/windows/run_physics_viewer.ps1
./tools/physics/scripts/windows/run_physics_viewer.ps1 -Scenario example/falling_box
```

```sh
./tools/physics/scripts/linux/build_physics_viewer.sh --configuration development
./tools/physics/scripts/linux/run_physics_viewer.sh --scenario example/falling_box
```

The viewer opens on Benchmarks by default. `--scenario example/falling_box` (PowerShell `-Scenario example/falling_box`) opens an example directly

## Saved benchmark results

Choose a case and saved run on the Benchmarks tab without simulating physics. Rows show the run date in UTC, name and build. Use All, With recordings or Without recordings to filter the list. A run with at least one remaining associated recording appears under With recordings. Missing recordings and recording Off runs appear under Without recordings. Runs whose recording status cannot be read remain visible under All. Refresh rechecks files changed outside the viewer. Select a worker count, measurement and individual sample, then Play recording when available. Open report opens the detailed report. Back preserves the selected run and sample

Delete all recordings in the top bar cleans recordings across saved runs and cases with one confirmation, regardless of the current filter. It searches `results/`, `build/benchmark-results/windows_amd64/` and `build/benchmark-results/linux_amd64/`. Review the file/run counts, size and scrollable details before confirming. Unreadable runs and unsafe targets are listed as excluded. Pending/failed runs, partial captures and unassociated files are retained

Delete recordings on Results still offers the selected sample or all recordings in that run, including an explicitly opened external run. All deletion scopes retain CSV measurements, reports and original recording/timing conditions. Cancel or Escape before removal changes no files. Stop during removal leaves completed deletions in place. Locked files are reported while cleanup continues with the remaining files. Workspace cleanup and failed per-run cleanup keep their outcomes visible until Close, with every failed filename and reason in the scrollable details. Deleting the last recording moves the run to Without recordings while keeping its numerical Results open

Cleanup opened over setup preserves the form. Cleanup opened over replay pauses it, and cancelling resumes its previous state. Confirmed cleanup closes a replay/comparison view that holds a target recording before removing that file

Recording and Timing identify the saved measurement conditions. Total physics time covers all measured steps, and Mean per step divides it by the saved step count. Missing legacy conditions remain unavailable. Legacy CSVs and replay v1/v2/v3 remain readable for supported content

Runs are discovered under the selected package's `build/benchmark-results/<host>/` and `results/` roots on entry or Refresh. The viewer has no filesystem browser. Use CLI `--results` for an explicit path. Raw overhead files require package `c_abi_overhead/native`, `c_abi_overhead/c` or `c_abi_overhead` when the origin is unavailable

## Examples

The Examples tab groups Showcases and API demonstrations. Selecting a supported case opens it directly. Motion offers Play/Pause, Step, Reset and speed. Controllable examples offer Scripted/WASD, with a session reset when changing input mode. Diagnostics use Next operation. Multi-trial playback pauses at the next trial's Reset observation before advancing its physics. API cases without useful visual observations remain available through the native example runner. Examples have no recording controls

The viewer and capture commands reject live selection for the nine API examples whose catalog entries have no visual adapter. Three more headless programs (`destruction_cook`, `destruction_prefractured` and `large_world_precision`) have no catalog entry. Run all twelve through the [native example runner](../../../docs/odin/EXAMPLES.md). Saved recordings remain playable independently of live viewer and capture support

Each destruction showcase has two transparent cards. The upper-left card contains the case title and measurements. The upper-right card contains playback state, the action hint, transport and scene controls. Live and Demo show the latest native world-step CPU time, the session mean and peak, and the worker and solver settings. Timings exclude case actions, observation and rendering. The values stay with the displayed image on pause or a rejected update, and Reset clears the timing samples. Replay shows a dash for live timing and for scene measurements absent from the recording. The scene uses FXAA on supported hardware, with interface text and pointer feedback drawn at window resolution

### Slice Lab

Hold the left mouse button and swipe through a sphere to cut it. Use Demo cut for a scripted stroke. See the [Slice Lab guide](../../../examples/showcases/destruction_slice/README.md#slice-lab) for controls and capture commands

The overlay shows runtime cuts and current pieces. The performance log records the complete Slice input call as Input CPU. Native Physics excludes input and collision-capacity preflight, while CPU simulation-step time includes preflight and cut work. Physics and fracture values are CPU elapsed times, and replay leaves native timings unavailable. Original sphere cooking happens outside the displayed timings

### Sphere slicing comparison

Mesh and Convex Compound use the same swipe controls with different colliders for curved pieces. See the [sphere slicing comparison](../../../examples/showcases/destruction_slice/README.md#sphere-slicing-comparison) for the two scene IDs and their behavior

### Destruction showcases

The four scenes below share their HUD with Citadel Fall, Slice Lab and both Sphere Slicing scenes. The overlay shows each scene's measurements, such as bridge shots and runtime cuts, blast exposure, moving-front state or the number of remaining breach components

Destruction CPU shows the latest runtime sample in milliseconds, with the session average and peak below it. Watchtower Bridge samples ticks that submit damage or cutting work, including contact processing and support checks on those ticks. Citadel Fall, Slice Lab and both Sphere Slicing scenes sample successful runtime cuts. Physics CPU measures the engine step separately. The HUD holds the latest destruction sample between events, clears the timings on Reset and displays dashes when no live sample is available

| Scene and ID | Live action |
| --- | --- |
| Watchtower Bridge, `example/destruction_connectivity` | Click to fire at a pier, approach or watchtower. Impacts chip supported stone and can remove enough bearing for a section to fall and break again on contact |
| Blast and Cover, `example/destruction_blast_cover` | Click the courtyard floor to place the charge, choose strength 16 or 32 and press Detonate. Compare the exposed and sheltered gatehouses. A later blast uses the screen geometry left by earlier damage |
| Moving Destruction Front, `example/destruction_moving_front` | Click the ground to position the breaker along its rail while held. Start breaker powers the sweep and chips stone at contact. Hold breaker stops the tool while debris keeps moving. Reverse changes travel direction |
| Precision Breaching, `example/destruction_precision_breach` | Click a visible masonry surface. Aim into the crater to deepen it, at the rim to widen it or at a loose piece to cut it again. Test opening launches the inspection ball along the guide |

All four scenes open in Live mode with physics running. Pause holds the simulation while you place charges, detonate, cut the wall or launch the inspection ball. Step advances physics once and Reset restores the intact scene. Demo runs the authored sequence through the same native actions. Use Live to return to interactive input, and Examples or Escape to return to the chooser

**Clear Settled Rubble** removes sleeping, unanchored pieces without external constraints. It reports the count and mass removed. Supported masonry, moving debris and the scene tools remain in place. You can keep acting as long as eligible material and resources remain. A precision or memory refusal can affect one hit. An action can also report partial success when some hits break stone and others reach the precision limit

A memory refusal before the action changes the scene leaves the controls available. If the simulation commits changes that the viewer cannot display, the last frame stays visible and the scene controls pause. Use **Reset** to start the scene again

See the [Watchtower Bridge guide](../../../examples/showcases/destruction_connectivity/README.md) for aiming and structural behavior

Open any scene above from the repository root with Windows PowerShell 7. Supply the scene ID as `-Scenario ID` and choose `-Input live` or `-Input scripted`. Add `-Workers N` to use 1..32 physics workers, with one worker by default. Reset and Demo/Live switches preserve the selected count

```powershell
& .\tools\physics\scripts\windows\run_physics_viewer.ps1 -Configuration release -Scenario example/destruction_connectivity -Input live -Workers 8
```

On Linux, use `--workers N` with `--scenario ID`. Worker selection also supports Citadel Fall, Slice Lab and both Sphere Slicing scenes. Other API examples reject an explicit worker count. Recipe startup takes its worker count from the recipe's `settings.workers` field

### Citadel Fall

Press Space to begin the strike. See the [Citadel Fall guide](../../../examples/showcases/destruction_citadel/README.md) for the scene, camera controls and capture workflow

The overlay shows current wall pieces, runtime cuts and the first impact tick when available. Open Details for recent FPS, frame wall time, average and peak CPU costs, and the complete first-impact frame time. Expand the card for Input CPU, latest per-call costs, peak simulation ticks, solver settings and the full impact-frame breakdown. The disclosure preference survives scene reset. The card captures pointer input so its controls cannot orbit or zoom the scene

Physics covers only the engine step. Update also includes damage, fracture and observation capture, so its physics and fracture subcomponents must not be added to it again. Mesh prep covers renderer resource checks, CPU mesh preparation and upload submission after the update, including later cuts. Stage timers measure CPU elapsed time and do not establish asynchronous GPU completion

The impact sample is finalized after drawing and presentation. Details identifies its playback frame, impact simulation tick, covered simulation ticks and update count, then lists the associated physics, fracture, Update, Mesh prep, render CPU and present/wait totals. Playback frame numbers count measured running frames, exclude paused idle draws and restart on reset. An impact during a paused manual step reports frame timing unavailable. Frame wall time includes presentation, VSync and frame-cap waiting through EndDrawing, rather than screen scan-out latency

The panel refreshes four times per second and immediately after the first impact frame completes, retains results while paused or completed, and clears timing samples on reset. Replay leaves native physics and impact-frame timing unavailable. The initial impact frame is one observation, while the table continues recording later destruction costs

During live cuts, unchanged bodies retain their entity and geometry IDs. The renderer retains its shader, effects texture and existing meshes, uploads new fragment geometry once and grows only the instance storage that needs more capacity. Resource admission includes temporary allocations, and a rejected update retains the displayed resources. Ground-plane shadow projections are prepared once per displayed frame, while off-plane surfaces retain the original shadow equation

Viewport memory admission includes color/depth attachments and both targets during resize. A replacement target must be complete before the previous target is released. A rejected resize pauses playback and preserves the last complete image. Repeated failed requests do not allocate another target each frame, and reducing the window can restore admission

Running playback prints a `VIEWER_PERF` summary on completion or close. Frame times include presentation and frame limiting, while the stage timers measure CPU elapsed time for Slice input, simulation updates, resource reconciliation, rendering and presentation. Input includes capture, projection, path admission and pending-cut submission. Physics covers the engine step and excludes input and collision-capacity preflight. The worst-frame entry records those stages from the same displayed frame. These are interactive diagnostics, not GPU timer measurements or a repeatability qualification

| Input | Action |
| --- | --- |
| Space | Play/pause motion, restart a finished replay, next operation for live diagnostics |
| Right / Left | Next observation / previous recorded observation |
| R / Home | Reset the example or replay |
| End | Last replay frame |
| Escape | Close the open dialog, or return to the list |
| F | Fit visible content |
| Right drag / middle drag / wheel | Look around / pan / zoom |
| Alt + left drag / Shift + right drag | Orbit the surface under the pointer / pan |
| Left click | Focus the scene or comparison pane |
| WASD / Q,E | Move the camera / move down and up |
| Shift | Move the camera faster |
| WASD with Controls set to WASD | Camera-relative character movement or authored vehicle/tank controls |

Text fields, dialogs, lost focus and paused playback block controller input. WASD controls the example during playback when that mode is selected, otherwise it moves the camera. Alt + left drag orbits the surface under the pointer, or the scene centre over empty space. A camera drag stays with its starting pane. Scene clicks focus a pane without selecting objects

Dynamic bodies are orange. Container walls and floor show only outlines so the bodies inside remain visible. Other scenes show solid static geometry

## Benchmark launch and recordings

Run new exposes thread counts, repeats and applicable shape/workload settings. Click the Thread counts summary to open its checkbox grid. Select all selects every available count, Select none clears it, and each tile toggles one count. Each selected count runs separately with the chosen number of repeats. The selection is limited to the available CPUs and the existing 64-worker limit. An empty selection disables both launch actions

Selections apply immediately. Done, Escape or clicking outside closes the chooser and retains them. Arrow keys move focus, Space toggles a count, and Tab/Shift+Tab reach the bulk actions and Done. The form shows the selected counts and repeats before launch. Fresh and reset forms select one worker

The case list and Benchmarks/Examples tabs remain usable during setup. Selecting another case keeps setup open and retains thread counts, repeats and Save replay, while loading that case's workload defaults. Cases without recording support produce numerical results only and retain the Save replay preference for returning to a supported case. Selecting the same case or pressing Run new again keeps the draft. Examples exits setup, and returning to Benchmarks shows saved runs. Navigation never starts a benchmark. Open confirmation dialogs and choosers temporarily own input

Save replay defaults Off for fresh and reset launches. On is available for container, pyramid, ragdoll stair tumble and the two noncontact constraint cases. Contact Islands offers Save baseline replay because its extra component measurements are not recorded. Other cases produce numerical results only

Run again restores known saved workload values and recording mode. Complete any missing legacy settings before launching. Reset defaults restores the package defaults, including recording Off. Static shape accepts Box or Hull, while dynamic Shape offers Box, Sphere, Capsule, Cylinder and Hull. Fields support Ctrl+A/C/X/V, Tab/Shift+Tab, Home/End, arrows and Shift selection. Enter accepts an edit and Escape restores its previous value

- **Build and benchmark:** compile current source, then run the selected workload after successful compilation
- **Benchmark:** run prepared binaries directly. It does not check source changes or build automatically. Choose Build and benchmark after source/toolchain changes or when binaries are missing

Both actions validate the settings and keep the same window open with the selected case, current stage, latest diagnostic and Total elapsed, including host startup and compilation. Cancel or Escape stops the launched work and retains partial output. Closing the application also stops it. GUI launches have no timeout

Success opens the completed result. Failure shows the exit or OS error and diagnostic output, with Back to settings for correction. Open log opens `build/physics-viewer/runs/<attempt>/launch.log`, which contains the full build/run output. Each attempt is retained separately

Recordings capture the actual measured world. Recording can affect cache, memory, total runtime and the timing method, so compare samples with matching conditions. See [playback recording and CSV timing fields](../../../BENCHMARK.md#optional-playback-recording) for measurement details

## Replay

Select an individual benchmark sample to replay its associated recording without running physics. A median or sample without an association has no replay. An associated file that has been deleted shows Recording missing and is excluded from the comparison picker. With recordings means file presence, so a corrupt recording can still appear there and can be deleted, but playback admission continues to reject it. With no association, saved Off shows Recording off for supported cases or Replay unsupported for other cases. Saved On shows Not recorded for this measurement, and an unknown saved mode shows Replay unavailable. Replay offers Loop Off/On

Sample Replay and saved-run Compare check the exact worker, sample and measurement association. Linked files, incomplete recordings and worker, measured-extent or supplied-workload mismatches are rejected while keeping the current panes and selected result

Compare requires matching nonempty case IDs, axes and timesteps. Recordings with different settings remain comparable. Panes A/B show whether settings and source metadata match, differ or are unavailable. Hover Settings or Source to inspect recorded values and scroll longer settings. Missing legacy metadata remains unavailable

Linked playback aligns cycle, phase and tick over the common range. Unlink playback to inspect unequal tails. Camera linking is independent. Playback/camera links and Close comparison appear above the scenes

## Finite CPU and GPU diagnostics

Use the existing viewer Run command with paired `--diagnostic-frames N` and `--timing-output PATH` options. The output must be new and its parent must exist. Diagnostics accept 2..10000 displayed frames for one live scenario/recipe or replay, and exclude results, comparisons, screenshots and explicit seek. Live control is scripted, speed is 1x, and each displayed frame advances exactly one native step or replay observation after the initial observation. This fixed work differs from ordinary real-time catch-up playback

```sh
./tools/physics/scripts/linux/run_physics_viewer.sh --configuration release --scenario example/destruction_slice --diagnostic-frames 540 --timing-output build/physics-viewer/linux/release/slice-timing.csv --frame-pacing capped --timeout-seconds 30
```

Windows uses `-DiagnosticFrames`, `-TimingOutput`, `-FramePacing` and `-TimeoutSeconds` with the native PowerShell Run owner. Use its existing build directory, such as `build/physics-viewer/windows/release/slice-timing.csv`, for the new output. `--build-directory PATH` on Linux or `-BuildDirectory PATH` on Windows selects an already prepared viewer directory for a retained baseline, without building or changing its executable

Capped pacing retains the requested VSync and 60 FPS cap. Uncapped pacing is available only with diagnostics. Controls cannot reset or alter the finite workload. A multi-trial Reset observation remains part of the diagnostic sequence, while ordinary interactive playback keeps its pause at that boundary

The existing Performance owner reserves frame rows before timing and writes CSV only after the finite run. Rows retain initial frame costs, update/physics/fracture/reconciliation, target preparation, transform/upload, draw submission, composition, UI, present and frame wall time. Startup logs separately record window creation, font loading and content opening. Physics/fracture nest inside update, and render subregions overlap the existing broad render timer, so these values must not be summed as independent costs

GPU timing uses a fixed 16-slot OpenGL elapsed-query ring in the actual rendering context. Results are read only when available. No `glFinish`, blocking result read, per-frame diagnostic allocation or timed CSV write is used. The final ready-result drain has a 200 ms ceiling. The output identifies actual GL vendor/renderer/version, timer bits, unavailable/dropped/pending samples and completed coverage. GPU elapsed measures a graphics-command interval including gaps, rather than GPU busy utilization, driver CPU compilation time, shader registers or occupancy

Normal interactive playback allocates no diagnostic row buffer or GPU queries. A finite run that closes early or encounters a failure returns nonzero and retains completed rows where export remains possible. Driver shader caches are left untouched, and a new process does not establish a cold driver cache. Repeatability and performance acceptance require matching work and settings, not just a single favorable frame

## Renderer selection

`--renderer instanced|indirect` selects the viewer renderer. The default is `instanced`, with CPU frustum rejection and style buffers admitted when needed. Both paths use the same camera, geometry, lighting and material equations

`indirect` loads raw OpenGL procedures from the active context. It requires OpenGL 4.3 or the complete compute, shader-storage, multi-draw-indirect, base-instance and dependent extension set, sufficient storage/workgroup limits, and successful shader compilation/linking. `VIEWER_RENDERER` logs the actual vendor, device, version, extension coverage and limits. Explicit unsupported selection exits nonzero without substituting another renderer

The indirect path keeps stable geometry ranges in a persistent vertex arena. Compute writes culled instance transforms and per-geometry/style command counts, and multi-draw indirect consumes those commands after command, vertex-attribute and shader-storage barriers. Three bounded frame slots retain their GPU owners until their fences signal. A busy ring preserves the previous interactive viewport image and reports a pending frame. Finite diagnostics return nonzero rather than recording that stale image as a matching-frame sample. Arena growth also waits for prior users without blocking the CPU. Renderer teardown releases its owners through the active context

Diagnostics distinguish submitted instances from visibility. Indirect GPU-visible/culled counts are `Unavailable`, because the renderer performs no synchronous count readback. The CSV also records selected renderer, pending-frame count, compute dispatches and GL errors. Upload bytes include command/input uploads separately from geometry uploads. CPU and GPU reservation estimates exclude driver metadata and must not be interpreted as measured device residency

## CLI entry points

Use `--replay`, `--compare`, `--results`, `--scenario` or `--recipe` to open content directly. Ordinary scenario startup accepts `--input live|scripted`, preserving the case default when omitted. `--frame`, `--window-size` and `--memory-mib` control the initial frame, window and memory budget. `--screenshot PATH` exports a PNG and exits, refusing an existing destination. There is no GUI screenshot export
